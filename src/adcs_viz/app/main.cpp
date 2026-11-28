#include "adcs_msgs/msg/rigidbody.hpp"
#include "adcs_msgs/msg/spacecraft.hpp"
#include "rclcpp/rclcpp.hpp"
#include <QApplication>
#include <QTimer>
#include <mutex>
#include <rclcpp/utilities.hpp>
#include <thread>

import adcs.GLSimWidget;

using Eigen::AngleAxisf;
using Eigen::Quaternionf;
using Eigen::Vector3f;
using adcs::GLSimWidget;
using adcs::Scene;
using rclcpp::executors::MultiThreadedExecutor;
using rclcpp::Node;
using rclcpp::Subscription;


class VizNode : public Node {

    Scene& mScene;

    Subscription<adcs_msgs::msg::Spacecraft>::SharedPtr mSpacecraftSub;
    Subscription<adcs_msgs::msg::Rigidbody>::SharedPtr mPlanetSub;


    void updateSpacecraft (const adcs_msgs::msg::Spacecraft& msg) {
    
        const std::scoped_lock lock (mScene.mutex);

        const auto& pos = msg.rigidbody.transform.position;
        mScene.spacecraft.position << pos.x, pos.y, pos.z;

        const auto& rot = msg.rigidbody.transform.rotation;
        mScene.spacecraft.rotation.coeffs() << rot.x, rot.y, rot.z, rot.w;
    }

    void updatePlanet (const adcs_msgs::msg::Rigidbody& msg) {

        const std::scoped_lock lock (mScene.mutex);

        const auto& pos = msg.transform.position;
        mScene.planet.position << pos.x, pos.y, pos.z;

        const auto& rot = msg.transform.rotation;
        mScene.planet.rotation.coeffs() << rot.x, rot.y, rot.z, rot.w;
    }

public:

    VizNode(
        Scene& aScene
    )
    : Node("viz_node")
    , mScene(aScene)
    , mSpacecraftSub(create_subscription<adcs_msgs::msg::Spacecraft>(
        "adcs/spacecraft", 10, [this] (const adcs_msgs::msg::Spacecraft& msg) { this->updateSpacecraft(msg); }
    ))
    , mPlanetSub(create_subscription<adcs_msgs::msg::Rigidbody>(
        "adcs/planet", 10, [this] (const adcs_msgs::msg::Rigidbody& msg) { this->updatePlanet(msg); }
    ))
    {
        const float& pi = std::numbers::pi_v<float>;
        const Vector3f cameraRot = Vector3f(-36.0f, 45.0f, 0.0f) * pi / 180.0f;

        const std::scoped_lock lock (mScene.mutex);

        mScene.planet.position = Vector3f::Zero();
        mScene.planet.rotation = Quaternionf::Identity();

        mScene.spacecraft.position = Vector3f::Zero();
        mScene.spacecraft.rotation = Quaternionf::Identity();

        mScene.camera.position = Vector3f(5.0f, 5.0f, 5.0f);
        mScene.camera.rotation =
            AngleAxisf(cameraRot.y(), Vector3f::UnitY())
          * AngleAxisf(cameraRot.x(), Vector3f::UnitX())
          * AngleAxisf(cameraRot.z(), Vector3f::UnitZ());
    }
};


int main(int argc, char* argv[]) {

    // Data
    Scene scene;

    // ROS2

    rclcpp::init(argc, argv);
    MultiThreadedExecutor executor;

    auto node = std::make_shared<VizNode>(scene);
    executor.add_node(node); 
    std::jthread spin_thread([&executor]() { executor.spin(); });

    // Qt

    QApplication app (argc, argv);
    rclcpp::on_shutdown([&]() { app.quit(); });

    GLSimWidget window (scene);
    window.show();

    QTimer display;
    QObject::connect(&display, &QTimer::timeout, [&]() { window.update(); });
    display.start(static_cast<int>(1.0f / 120.0f * 1000.0f));

    // Event Loop
    int status = app.exec();
    executor.cancel();
    rclcpp::shutdown();
    return status;
}
