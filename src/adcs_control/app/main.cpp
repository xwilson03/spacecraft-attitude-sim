#include "adcs_msgs/msg/attitude_cmd.hpp"
#include "adcs_msgs/msg/spacecraft.hpp"
#include <Eigen/Dense>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>

import adcs.PDController;

using Eigen::Vector3f;
using adcs::PDController;
using rclcpp::Node;
using rclcpp::Publisher;
using rclcpp::Subscription;
using rclcpp::TimerBase;


class ControlNode : public Node {

    PDController<float> mRWheelXActuatorController;
    PDController<float> mRWheelYActuatorController;
    PDController<float> mRWheelZActuatorController;

    std::mutex mSpacecraftMsgMutex;
    adcs_msgs::msg::Spacecraft::ConstSharedPtr mLastSpacecraftMsg;
    Subscription<adcs_msgs::msg::Spacecraft>::SharedPtr mSpacecraftSub;

    adcs_msgs::msg::AttitudeCmd mAttitudeCmdMsg;
    Publisher<adcs_msgs::msg::AttitudeCmd>::SharedPtr mAttitudeCmdPub;

    const float mPublishInterval = 0.01f;
    TimerBase::SharedPtr mPublishTimer;


    void publishControlSetpoints () {

        // Compute delta time
        const rclcpp::Time now = this->now();
        const rclcpp::Time last (mAttitudeCmdMsg.header.stamp, this->get_clock()->get_clock_type());
        const rclcpp::Duration deltaTime = now - last;

        std::scoped_lock lock (mSpacecraftMsgMutex);
        if (mLastSpacecraftMsg == nullptr) return;
        const auto& spacecraftMsg = *mLastSpacecraftMsg;

        // Compute craft momentum
        const auto& craftW = spacecraftMsg.rigidbody.angular_velocity;
        const auto& craftJ = spacecraftMsg.rigidbody.rotational_inertia;
        const Vector3f craftH (
            craftW.x * craftJ.x,
            craftW.y * craftJ.y,
            craftW.z * craftJ.z
        );

        // Find craft intermediate axis
        std::vector<std::pair<float, size_t>> craftJSorted = {
            {craftJ.x, 0u},
            {craftJ.y, 1u},
            {craftJ.z, 2u}
        };
        std::sort(craftJSorted.begin(), craftJSorted.end());
        const size_t craftIntermediateAxis = craftJSorted[1].second;

        // Compute craft momentum error (goal is to zero non-intermediate axes)
        Vector3f craftHError = -craftH;
        craftHError(craftIntermediateAxis) = 0.0f;

        // Set rwheel error to -craft error (3rd law)
        const Vector3f rWheelWError (
            -craftHError.x() / spacecraftMsg.rwheel_x.rotational_inertia,
            -craftHError.y() / spacecraftMsg.rwheel_y.rotational_inertia,
            -craftHError.z() / spacecraftMsg.rwheel_z.rotational_inertia
        );

        // Set mtorq error to rwheel H
        const float desaturationTime = 1.0f; // realistically, the mtorqs are way too weak for this to actually limit their effort
        const Vector3f magtorqueTorqueGoal (
            -spacecraftMsg.rwheel_x.rigidbody.angular_velocity.x * spacecraftMsg.rwheel_x.rotational_inertia / desaturationTime,
            -spacecraftMsg.rwheel_y.rigidbody.angular_velocity.y * spacecraftMsg.rwheel_y.rotational_inertia / desaturationTime,
            -spacecraftMsg.rwheel_z.rigidbody.angular_velocity.z * spacecraftMsg.rwheel_z.rotational_inertia / desaturationTime
        );
        const Vector3f earthFieldCraft (
            spacecraftMsg.earth_field_craft.magnetic_field.x,
            spacecraftMsg.earth_field_craft.magnetic_field.y,
            spacecraftMsg.earth_field_craft.magnetic_field.z
        );
        const Vector3f magtorqueDipoleGoal = earthFieldCraft.cross(magtorqueTorqueGoal) / earthFieldCraft.squaredNorm();

        // Update message and publish
        mAttitudeCmdMsg.header.stamp = now;

        mAttitudeCmdMsg.rwheel_voltages = {
            mRWheelXActuatorController.computeEffort(rWheelWError.x(), deltaTime.seconds()),
            mRWheelYActuatorController.computeEffort(rWheelWError.y(), deltaTime.seconds()),
            mRWheelZActuatorController.computeEffort(rWheelWError.z(), deltaTime.seconds())
        };

        mAttitudeCmdMsg.mtorq_dipoles = {
            magtorqueDipoleGoal.x(),
            magtorqueDipoleGoal.y(),
            magtorqueDipoleGoal.z()
        };

        mAttitudeCmdPub->publish(mAttitudeCmdMsg);
    };

public:

    ControlNode()
    : Node("control_node")
    , mSpacecraftSub(create_subscription<adcs_msgs::msg::Spacecraft>(
        "adcs/spacecraft", 10, [this](adcs_msgs::msg::Spacecraft::ConstSharedPtr msg) {
            std::scoped_lock lock (mSpacecraftMsgMutex);
            mLastSpacecraftMsg = msg;
        }
    ))
    , mAttitudeCmdPub(create_publisher<adcs_msgs::msg::AttitudeCmd>("adcs/cmd/attitude", 10))
    , mPublishTimer(create_timer(std::chrono::duration<float>(mPublishInterval), [this]() { this->publishControlSetpoints(); }))
    {
        mRWheelXActuatorController.setKP(1.0f);
        mRWheelYActuatorController.setKP(1.0f);
        mRWheelZActuatorController.setKP(1.0f);
        mRWheelXActuatorController.setKD(0.0f);
        mRWheelYActuatorController.setKD(0.0f);
        mRWheelZActuatorController.setKD(0.0f);
    }
};


int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControlNode>());
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
