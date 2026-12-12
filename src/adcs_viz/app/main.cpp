#include "adcs_msgs/msg/rigidbody.hpp"
#include "rclcpp/rclcpp.hpp"
#include <QApplication>
#include <QTimer>
#include <format>
#include <functional>
#include <mutex>
#include <rclcpp/utilities.hpp>
#include <thread>
#include <vector>

import adcs.GLSimWidget;

using adcs::GLSimWidget;
using adcs::Scene;
using Eigen::Matrix3f;
using Eigen::Quaternionf;
using Eigen::Vector3f;
using rcl_interfaces::msg::SetParametersResult;
using rclcpp::Node;
using rclcpp::Parameter;
using rclcpp::ParameterCallbackHandle;
using rclcpp::ParameterEventHandler;
using rclcpp::Subscription;
using rclcpp::executors::MultiThreadedExecutor;
using rclcpp::node_interfaces::OnSetParametersCallbackHandle;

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
        mScene.spacecraft.position << pos.x, pos.y, pos.z;

        const auto& rot = msg.transform.rotation;
        mScene.spacecraft.rotation.coeffs() << rot.x, rot.y, rot.z, rot.w;

        updateCamera();
    }

    void updatePlanet (const adcs_msgs::msg::Rigidbody& msg) {

        const std::scoped_lock lock(mScene.mutex);

        const auto& pos = msg.transform.position;
        mScene.planet.position << pos.x, pos.y, pos.z;

        const auto& rot = msg.transform.rotation;
        mScene.planet.rotation.coeffs() << rot.x, rot.y, rot.z, rot.w;

        const auto& scale = msg.transform.scale;
        mScene.planet.scale << scale.x, scale.y, scale.z;
    }

public:
    VizNode (Scene& aScene)
    : Node("viz_node")
    , mScene(aScene)
    , mParamSub(this)
    , mSpacecraftSub(
          create_subscription<adcs_msgs::msg::Rigidbody>(
              "spacecraft", 10, [this] (const adcs_msgs::msg::Rigidbody& msg) { this->updateSpacecraft(msg); }
          )
      )
    , mPlanetSub(
          create_subscription<adcs_msgs::msg::Rigidbody>(
              "planet", 10, [this] (const adcs_msgs::msg::Rigidbody& msg) { this->updatePlanet(msg); }
          )
      ) {
        // Set up parameter validation

        const auto validateParams = [] (const std::vector<Parameter>& params) {
            SetParametersResult result;
            result.successful = true;

            for (const auto& param : params) {
                const auto param_name = param.get_name();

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
            const auto             normal = param.as_double_array();
            mOrbitNormal                  = Vector3f(normal[0], normal[1], normal[2]).normalized();
        };

        const auto onCameraOffsetM = [this] (const Parameter& param) {
            const std::scoped_lock lock(mScene.mutex);
            const auto             offset = param.as_double_array();
            mCameraOffset                 = Vector3f(offset[0], offset[1], offset[2]);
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
    rclcpp::on_shutdown([&] () { app.quit(); });

    GLSimWidget window(scene);
    window.show();

    QTimer display;
    QObject::connect(&display, &QTimer::timeout, [&] () { window.update(); });
    display.start(static_cast<int>(1.0f / 120.0f * 1000.0f));

    // Event Loop
    int status = app.exec();
    executor.cancel();
    rclcpp::shutdown();
    return status;
}
