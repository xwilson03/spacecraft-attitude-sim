#include "adcs_msgs/msg/rigidbody.hpp"
#include <cstdlib>
#include <exception>
#include <format>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <qapplication.h>
#include <qobject.h>
#include <qtimer.h>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/parameter_event_handler.hpp>
#include <rclcpp/parameter_value.hpp>
#include <rclcpp/utilities.hpp>
#include <thread>
#include <utility>
#include <vector>

import adcs.GLSimWidget;

// NOLINTBEGIN(misc-include-cleaner)
using adcs::GLSimWidget;
using adcs::Scene;
using Eigen::Matrix3f;
using Eigen::Quaternionf;
using Eigen::Vector3f;
// NOLINTEND(misc-include-cleaner)
using rcl_interfaces::msg::SetParametersResult;
using rclcpp::Node;
using rclcpp::Parameter;
using rclcpp::ParameterCallbackHandle;
using rclcpp::ParameterEventHandler;
using rclcpp::Subscription;
using rclcpp::executors::MultiThreadedExecutor;
using rclcpp::node_interfaces::OnSetParametersCallbackHandle;

constexpr int   kQosDepth      = 10;
constexpr float kDisplayRateHz = 120.0f;
constexpr float kMsPerSecond   = 1000.0f;

using ParamCallback = std::function<void(const Parameter&)>;

class VizNode : public Node {

    Scene& mScene;

    OnSetParametersCallbackHandle::SharedPtr        mParamValidatorHandle;
    ParameterEventHandler                           mParamSub;
    std::vector<ParameterCallbackHandle::SharedPtr> mParamHandles;

    Subscription<adcs_msgs::msg::Rigidbody>::SharedPtr mSpacecraftSub;
    Subscription<adcs_msgs::msg::Rigidbody>::SharedPtr mPlanetSub;

    Vector3f mCameraOffset = Vector3f::Zero();
    Vector3f mOrbitNormal  = Vector3f::UnitY();

    void updateCamera () {

        // Assume sim's start direction if planet/craft haven't moved
        const Vector3f planetToCraft = mScene.spacecraft.position - mScene.planet.position;
        const Vector3f radial =
            planetToCraft.squaredNorm() > 0.0f ? planetToCraft.normalized() : mOrbitNormal.unitOrthogonal();

        Matrix3f orbitalFrameBasis;
        orbitalFrameBasis << radial, mOrbitNormal, radial.cross(mOrbitNormal);
        const Quaternionf orbitalFrameToScene(orbitalFrameBasis);

        // Look at craft, use orbit normal as up
        const Vector3f cameraPosition = orbitalFrameToScene * mCameraOffset;
        const Vector3f cameraBack     = cameraPosition.normalized();
        const Vector3f cameraRight    = mOrbitNormal.cross(cameraBack).normalized();
        const Vector3f cameraUp       = cameraBack.cross(cameraRight);
        Matrix3f       cameraBasis;
        cameraBasis << cameraRight, cameraUp, cameraBack;

        mScene.camera.position = cameraPosition;
        mScene.camera.rotation = Quaternionf(cameraBasis);
    }

    void updateSpacecraft (const adcs_msgs::msg::Rigidbody& msg) {

        const std::scoped_lock lock(mScene.mutex);

        const auto& pos = msg.transform.position;
        mScene.spacecraft.position << static_cast<float>(pos.x), static_cast<float>(pos.y), static_cast<float>(pos.z);

        const auto& rot = msg.transform.rotation;
        mScene.spacecraft.rotation.coeffs() << static_cast<float>(rot.x), static_cast<float>(rot.y),
            static_cast<float>(rot.z), static_cast<float>(rot.w);

        updateCamera();
    }

    void updatePlanet (const adcs_msgs::msg::Rigidbody& msg) {

        const std::scoped_lock lock(mScene.mutex);

        const auto& pos = msg.transform.position;
        mScene.planet.position << static_cast<float>(pos.x), static_cast<float>(pos.y), static_cast<float>(pos.z);

        const auto& rot = msg.transform.rotation;
        mScene.planet.rotation.coeffs() << static_cast<float>(rot.x), static_cast<float>(rot.y),
            static_cast<float>(rot.z), static_cast<float>(rot.w);

        const auto& scale = msg.transform.scale;
        mScene.planet.scale << static_cast<float>(scale.x), static_cast<float>(scale.y), static_cast<float>(scale.z);
    }

public:
    VizNode (Scene& aScene)
    : Node("viz_node")
    , mScene(aScene)
    , mParamSub(this)
    , mSpacecraftSub(
          create_subscription<adcs_msgs::msg::Rigidbody>(
              "spacecraft", kQosDepth, [this] (const adcs_msgs::msg::Rigidbody& msg) { this->updateSpacecraft(msg); }
          )
      )
    , mPlanetSub(
          create_subscription<adcs_msgs::msg::Rigidbody>(
              "planet", kQosDepth, [this] (const adcs_msgs::msg::Rigidbody& msg) { this->updatePlanet(msg); }
          )
      ) {
        // Set up parameter validation

        const auto validateParams = [] (const std::vector<Parameter>& params) {
            SetParametersResult result;
            result.successful = true;

            for (const auto& param : params) {
                const auto& param_name = param.get_name();

                // 3-float arrays
                if (param_name == "orbit_normal" || param_name == "camera_offset_m") {
                    if (param.as_double_array().size() != 3) {
                        result.successful = false;
                        result.reason     = std::format("{} must contain exactly 3 elements", param_name);
                        return result;
                    }
                }
            }

            return result;
        };

        mParamValidatorHandle = this->add_on_set_parameters_callback(validateParams);

        // Declare parameters

        this->declare_parameter("orbit_normal", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("camera_offset_m", rclcpp::PARAMETER_DOUBLE_ARRAY);

        // Parameter callbacks

        const auto onOrbitNormal = [this] (const Parameter& param) {
            const std::scoped_lock lock(mScene.mutex);
            const auto&            normal = param.as_double_array();
            mOrbitNormal =
                Vector3f(static_cast<float>(normal[0]), static_cast<float>(normal[1]), static_cast<float>(normal[2]))
                    .normalized();
        };

        const auto onCameraOffsetM = [this] (const Parameter& param) {
            const std::scoped_lock lock(mScene.mutex);
            const auto&            offset = param.as_double_array();
            mCameraOffset =
                Vector3f(static_cast<float>(offset[0]), static_cast<float>(offset[1]), static_cast<float>(offset[2]));
        };

        // Apply parameters, subscribe to updates

        const std::vector<std::pair<std::string, ParamCallback>> paramCallbacks {
            { "orbit_normal", onOrbitNormal },
            { "camera_offset_m", onCameraOffsetM },
        };

        for (const auto& [name, callback] : paramCallbacks) {
            callback(this->get_parameter(name));
            mParamHandles.push_back(mParamSub.add_parameter_callback(name, callback));
        }

        // Non-parameterized initialization

        const std::scoped_lock lock(mScene.mutex);

        mScene.planet.position = Vector3f::Zero();
        mScene.planet.rotation = Quaternionf::Identity();

        mScene.spacecraft.position = Vector3f::Zero();
        mScene.spacecraft.rotation = Quaternionf::Identity();

        updateCamera();
    }
};

int main (int argc, char* argv[]) {
    try {
        // Data
        Scene scene;

        // ROS2

        rclcpp::init(argc, argv);
        MultiThreadedExecutor executor;

        auto node = std::make_shared<VizNode>(scene);
        executor.add_node(node);
        std::jthread spin_thread([&executor] () { executor.spin(); });

        // Qt

        QApplication app(argc, argv);
        rclcpp::on_shutdown([&] () { QApplication::quit(); });

        GLSimWidget window(scene);
        window.show();

        QTimer display;
        QObject::connect(&display, &QTimer::timeout, [&] () { window.update(); });
        display.start(static_cast<int>(kMsPerSecond / kDisplayRateHz));

        // Event Loop
        int status = QApplication::exec();
        executor.cancel();
        rclcpp::shutdown();
        return status;
    } catch (const std::exception& e) {
        std::cerr << "adcs_viz: " << e.what() << '\n';
    } catch (...) {
        std::cerr << "adcs_viz: unknown exception\n";
    }
    return EXIT_FAILURE;
}
