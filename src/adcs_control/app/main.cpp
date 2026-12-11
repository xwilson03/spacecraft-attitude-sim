#include "adcs_msgs/msg/attitude_cmd.hpp"
#include "adcs_msgs/msg/control_goal.hpp"
#include "adcs_msgs/msg/spacecraft.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <mutex>
#include <utility>
#include <vector>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>

import adcs.PDController;

using Eigen::Vector3f;
using adcs::PDController;
using rcl_interfaces::msg::SetParametersResult;
using rclcpp::Node;
using rclcpp::Parameter;
using rclcpp::ParameterCallbackHandle;
using rclcpp::ParameterEventHandler;
using rclcpp::Publisher;
using rclcpp::Subscription;
using rclcpp::TimerBase;
using rclcpp::node_interfaces::OnSetParametersCallbackHandle;


class ControlNode : public Node {

    OnSetParametersCallbackHandle::SharedPtr mParamValidatorHandle;
    ParameterEventHandler mParamSub;
    std::vector<ParameterCallbackHandle::SharedPtr> mParamHandles;

    PDController<float> mRWheelXActuatorController;
    PDController<float> mRWheelYActuatorController;
    PDController<float> mRWheelZActuatorController;

    std::mutex mSpacecraftMsgMutex;
    adcs_msgs::msg::Spacecraft::ConstSharedPtr mLastSpacecraftMsg;
    Subscription<adcs_msgs::msg::Spacecraft>::SharedPtr mSpacecraftSub;

    adcs_msgs::msg::AttitudeCmd mAttitudeCmdMsg;
    Publisher<adcs_msgs::msg::AttitudeCmd>::SharedPtr mAttitudeCmdPub;

    adcs_msgs::msg::ControlGoal mControlGoalMsg;
    Publisher<adcs_msgs::msg::ControlGoal>::SharedPtr mControlGoalPub;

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

        // Publish goals for debug/visualization
        mControlGoalMsg.header.stamp = now;

        const Vector3f craftHGoal = craftH + craftHError;
        const Vector3f rWheelWGoal (
            spacecraftMsg.rwheel_x.rigidbody.angular_velocity.x + rWheelWError.x(),
            spacecraftMsg.rwheel_y.rigidbody.angular_velocity.y + rWheelWError.y(),
            spacecraftMsg.rwheel_z.rigidbody.angular_velocity.z + rWheelWError.z()
        );

        mControlGoalMsg.craft_momentum_goal.x = craftHGoal.x();
        mControlGoalMsg.craft_momentum_goal.y = craftHGoal.y();
        mControlGoalMsg.craft_momentum_goal.z = craftHGoal.z();

        mControlGoalMsg.rwheel_velocity_goal.x = rWheelWGoal.x();
        mControlGoalMsg.rwheel_velocity_goal.y = rWheelWGoal.y();
        mControlGoalMsg.rwheel_velocity_goal.z = rWheelWGoal.z();

        mControlGoalMsg.mtorq_torque_goal.x = magtorqueTorqueGoal.x();
        mControlGoalMsg.mtorq_torque_goal.y = magtorqueTorqueGoal.y();
        mControlGoalMsg.mtorq_torque_goal.z = magtorqueTorqueGoal.z();

        mControlGoalMsg.mtorq_dipole_goal.x = magtorqueDipoleGoal.x();
        mControlGoalMsg.mtorq_dipole_goal.y = magtorqueDipoleGoal.y();
        mControlGoalMsg.mtorq_dipole_goal.z = magtorqueDipoleGoal.z();

        mControlGoalPub->publish(mControlGoalMsg);
    };

public:

    ControlNode()
    : Node("control_node")
    , mParamSub(this)
    , mSpacecraftSub(create_subscription<adcs_msgs::msg::Spacecraft>(
        "spacecraft", 10, [this](adcs_msgs::msg::Spacecraft::ConstSharedPtr msg) {
            std::scoped_lock lock (mSpacecraftMsgMutex);
            mLastSpacecraftMsg = msg;
        }
    ))
    , mAttitudeCmdPub(create_publisher<adcs_msgs::msg::AttitudeCmd>("attitude_cmd", 10))
    , mControlGoalPub(create_publisher<adcs_msgs::msg::ControlGoal>("control_goal", 10))
    {
        int axisNum = 0;
        for (const auto& axis : {"x", "y", "z"}) {
            mRWheelSubs[axisNum] = create_subscription<adcs_msgs::msg::ReactionWheel>(
                std::format("rwheel/{}", axis), 10, [this, axisNum](adcs_msgs::msg::ReactionWheel::ConstSharedPtr msg) {
                    std::scoped_lock lock (mStateMsgMutex);
                    mLastRWheelMsgs[axisNum] = msg;
                }
            );
            axisNum++;
        }

        // Set up parameter validation

        const auto validateParams = [](const std::vector<Parameter>& params) {
            SetParametersResult result;
            result.successful = true;

            for (const auto& param : params) {
                const auto param_name = param.get_name();

                // 3-float arrays
                if (param_name == "spacecraft_rot_inertia_kgm2") {
                    if (param.as_double_array().size() != 3) {
                        result.successful = false;
                        result.reason = std::format("{} must contain exactly 3 elements", param_name);
                        return result;
                    }
                }
            }

            return result;
        };

        mParamValidatorHandle = this->add_on_set_parameters_callback(validateParams);


        // Declare parameters

        this->declare_parameter("spacecraft_rot_inertia_kgm2", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("rwheel_rot_inertia_kgm2", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("control_rate_hz", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_kp", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_kd", rclcpp::PARAMETER_DOUBLE);

        const auto onControlRateHz = [this](const Parameter& param) {
            const auto controlRateHz = param.as_double();
            const auto controlPeriodS = 1.0f / controlRateHz;
            if (mPublishTimer) mPublishTimer->cancel();
            mPublishTimer = create_timer(
                std::chrono::duration<float>(controlPeriodS),
                [this]() { this->publishControlSetpoints(); }
            );
        };

        const auto onRWheelKP = [this](const Parameter& param) {
            const auto rWheelKP = param.as_double();
            mRWheelXActuatorController.setKP(rWheelKP);
            mRWheelYActuatorController.setKP(rWheelKP);
            mRWheelZActuatorController.setKP(rWheelKP);
        };

        const auto onRWheelKD = [this](const Parameter& param) {
            const auto rWheelKD = param.as_double();
            mRWheelXActuatorController.setKD(rWheelKD);
            mRWheelYActuatorController.setKD(rWheelKD);
            mRWheelZActuatorController.setKD(rWheelKD);
        };

        const auto controlRateHz = this->get_parameter("control_rate_hz");
        const auto rWheelKP = this->get_parameter("rwheel_kp");
        const auto rWheelKD = this->get_parameter("rwheel_kd");

        onControlRateHz(controlRateHz);
        onRWheelKP(rWheelKP);
        onRWheelKD(rWheelKD);

        mParamHandles = {
            mParamSub.add_parameter_callback("control_rate_hz", onControlRateHz),
            mParamSub.add_parameter_callback("rwheel_kp", onRWheelKP),
            mParamSub.add_parameter_callback("rwheel_kd", onRWheelKD)
        };
    }
};


int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControlNode>());
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
