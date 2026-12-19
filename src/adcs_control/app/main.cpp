#include "adcs_msgs/msg/attitude_cmd.hpp"
#include "adcs_msgs/msg/control_goal.hpp"
#include "adcs_msgs/msg/reaction_wheel.hpp"
#include "adcs_msgs/msg/rigidbody.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <format>
#include <memory>
#include <mutex>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/parameter_event_handler.hpp>
#include <rclcpp/parameter_value.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp/utilities.hpp>
#include <utility>
#include <vector>

import adcs.PDController;

using adcs::PDController;
using Eigen::Vector3f;
using rcl_interfaces::msg::SetParametersResult;
using rclcpp::Node;
using rclcpp::Parameter;
using rclcpp::ParameterCallbackHandle;
using rclcpp::ParameterEventHandler;
using rclcpp::Publisher;
using rclcpp::Subscription;
using rclcpp::TimerBase;
using rclcpp::node_interfaces::OnSetParametersCallbackHandle;

constexpr int kQosDepth = 10;

class ControlNode : public Node {

    OnSetParametersCallbackHandle::SharedPtr        mParamValidatorHandle;
    ParameterEventHandler                           mParamSub;
    std::vector<ParameterCallbackHandle::SharedPtr> mParamHandles;

    Vector3f                           mCraftRotInertiaKgM2  = Vector3f::Zero();
    float                              mRWheelRotInertiaKgM2 = 0.0f;
    float                              mRWheelMotorConstant  = 0.0f;
    float                              mRWheelResistanceOhm  = 0.0f;
    std::array<PDController<float>, 3> mRWheelControllers;

    std::mutex mStateMsgMutex;

    adcs_msgs::msg::Rigidbody::ConstSharedPtr          mLastSpacecraftMsg;
    Subscription<adcs_msgs::msg::Rigidbody>::SharedPtr mSpacecraftSub;

    sensor_msgs::msg::MagneticField::ConstSharedPtr          mLastEarthFieldMsg;
    Subscription<sensor_msgs::msg::MagneticField>::SharedPtr mEarthFieldSub;

    std::array<adcs_msgs::msg::ReactionWheel::ConstSharedPtr, 3>          mLastRWheelMsgs;
    std::array<Subscription<adcs_msgs::msg::ReactionWheel>::SharedPtr, 3> mRWheelSubs;

    adcs_msgs::msg::AttitudeCmd                       mAttitudeCmdMsg;
    Publisher<adcs_msgs::msg::AttitudeCmd>::SharedPtr mAttitudeCmdPub;

    adcs_msgs::msg::ControlGoal                       mControlGoalMsg;
    Publisher<adcs_msgs::msg::ControlGoal>::SharedPtr mControlGoalPub;

    TimerBase::SharedPtr mPublishTimer;

    void publishControlSetpoints () {

        // Compute delta time
        const rclcpp::Time     now = this->now();
        const rclcpp::Time     last(mAttitudeCmdMsg.header.stamp, this->get_clock()->get_clock_type());
        const rclcpp::Duration deltaTime = now - last;

        std::scoped_lock lock(mStateMsgMutex);

        if (mLastSpacecraftMsg == nullptr) return;
        if (mLastEarthFieldMsg == nullptr) return;
        for (const auto& rwheelMsg : mLastRWheelMsgs)
            if (rwheelMsg == nullptr) return;

        const auto& spacecraftMsg = *mLastSpacecraftMsg;
        const auto& earthFieldMsg = *mLastEarthFieldMsg;

        const std::array rwheelW {
            mLastRWheelMsgs[0]->angular_velocity,
            mLastRWheelMsgs[1]->angular_velocity,
            mLastRWheelMsgs[2]->angular_velocity,
        };

        // Compute craft momentum
        const auto&     craftW = spacecraftMsg.angular_velocity;
        const Vector3f& craftJ = mCraftRotInertiaKgM2;
        const Vector3f  craftH {
            static_cast<float>(craftW.x) * craftJ.x(),
            static_cast<float>(craftW.y) * craftJ.y(),
            static_cast<float>(craftW.z) * craftJ.z(),
        };

        // Find craft intermediate axis
        std::vector<std::pair<float, std::ptrdiff_t>> craftJSorted = {
            { craftJ.x(), 0 },
            { craftJ.y(), 1 },
            { craftJ.z(), 2 },
        };
        std::sort(craftJSorted.begin(), craftJSorted.end());
        const auto craftIntermediateAxis = craftJSorted[1].second;

        // Compute craft momentum error (goal is to zero non-intermediate axes)
        Vector3f craftHError               = -craftH;
        craftHError(craftIntermediateAxis) = 0.0f;

        // Set rwheel error to -craft error (3rd law)
        const Vector3f rWheelWError = -craftHError / mRWheelRotInertiaKgM2;

        // Set mtorq error to rwheel H
        const float    desaturationTimeS = 1.0f;
        const Vector3f magtorqueTorqueGoal {
            -rwheelW[0] * mRWheelRotInertiaKgM2 / desaturationTimeS,
            -rwheelW[1] * mRWheelRotInertiaKgM2 / desaturationTimeS,
            -rwheelW[2] * mRWheelRotInertiaKgM2 / desaturationTimeS,
        };
        const Vector3f earthFieldCraft {
            static_cast<float>(earthFieldMsg.magnetic_field.x),
            static_cast<float>(earthFieldMsg.magnetic_field.y),
            static_cast<float>(earthFieldMsg.magnetic_field.z),
        };
        const Vector3f magtorqueDipoleGoal = earthFieldCraft.cross(magtorqueTorqueGoal) / earthFieldCraft.squaredNorm();

        // Update message and publish
        mAttitudeCmdMsg.header.stamp = now;

        const auto deltaTimeS = static_cast<float>(deltaTime.seconds());

        // Compute gyroscopic torque from rwheels, ignore intermediate axis
        const Vector3f rwheelWVec {
            rwheelW[0],
            rwheelW[1],
            rwheelW[2],
        };
        const Vector3f craftWVec {
            static_cast<float>(craftW.x),
            static_cast<float>(craftW.y),
            static_cast<float>(craftW.z),
        };
        Vector3f gyroTorque               = craftWVec.cross(mRWheelRotInertiaKgM2 * rwheelWVec);
        gyroTorque(craftIntermediateAxis) = 0.0f;

        // Use feedforward term to cancel gyroscopic torque
        const Vector3f feedforwardV = -gyroTorque * (mRWheelResistanceOhm / mRWheelMotorConstant);

        // Apply effort and feedforward as voltage on top of back-emf
        mAttitudeCmdMsg.rwheel_voltages = {
            mRWheelMotorConstant * rwheelW[0] + mRWheelControllers[0].computeEffort(rWheelWError.x(), deltaTimeS) +
                feedforwardV.x(),
            mRWheelMotorConstant * rwheelW[1] + mRWheelControllers[1].computeEffort(rWheelWError.y(), deltaTimeS) +
                feedforwardV.y(),
            mRWheelMotorConstant * rwheelW[2] + mRWheelControllers[2].computeEffort(rWheelWError.z(), deltaTimeS) +
                feedforwardV.z(),
        };

        mAttitudeCmdMsg.mtorq_dipoles = { magtorqueDipoleGoal.x(), magtorqueDipoleGoal.y(), magtorqueDipoleGoal.z() };

        mAttitudeCmdPub->publish(mAttitudeCmdMsg);

        // Publish goals for debug/visualization
        mControlGoalMsg.header.stamp = now;

        const Vector3f craftHGoal = craftH + craftHError;
        const Vector3f rWheelWGoal {
            rwheelW[0] + rWheelWError.x(),
            rwheelW[1] + rWheelWError.y(),
            rwheelW[2] + rWheelWError.z(),
        };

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
    ControlNode ()
    : Node("control_node")
    , mParamSub(this)
    , mSpacecraftSub(
          create_subscription<adcs_msgs::msg::Rigidbody>(
              "spacecraft",
              kQosDepth,
              [this] (adcs_msgs::msg::Rigidbody::ConstSharedPtr msg) {
                  std::scoped_lock lock(mStateMsgMutex);
                  mLastSpacecraftMsg = std::move(msg);
              }
          )
      )
    , mEarthFieldSub(
          create_subscription<sensor_msgs::msg::MagneticField>(
              "earth_field",
              kQosDepth,
              [this] (sensor_msgs::msg::MagneticField::ConstSharedPtr msg) {
                  std::scoped_lock lock(mStateMsgMutex);
                  mLastEarthFieldMsg = std::move(msg);
              }
          )
      )
    , mAttitudeCmdPub(create_publisher<adcs_msgs::msg::AttitudeCmd>("attitude_cmd", kQosDepth))
    , mControlGoalPub(create_publisher<adcs_msgs::msg::ControlGoal>("control_goal", kQosDepth)) {
        size_t axisNum = 0;
        for (const auto& axis : { "x", "y", "z" }) {
            const auto topic       = std::format("rwheel/{}", axis);
            const auto onRWheelMsg = [this, axisNum] (const adcs_msgs::msg::ReactionWheel::ConstSharedPtr& msg) {
                std::scoped_lock lock(mStateMsgMutex);
                mLastRWheelMsgs.at(axisNum) = msg;
            };
            mRWheelSubs.at(axisNum) = create_subscription<adcs_msgs::msg::ReactionWheel>(topic, kQosDepth, onRWheelMsg);
            axisNum++;
        }

        // Set up parameter validation

        const auto validateParams = [] (const std::vector<Parameter>& params) {
            SetParametersResult result;
            result.successful = true;

            for (const auto& param : params) {
                const auto& param_name = param.get_name();

                // 3-float arrays
                if (param_name == "spacecraft_rot_inertia_kgm2") {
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

        this->declare_parameter("spacecraft_rot_inertia_kgm2", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("rwheel_rot_inertia_kgm2", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_motor_constant", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_resistance_ohm", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("control_rate_hz", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_kp", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_kd", rclcpp::PARAMETER_DOUBLE);

        const auto onControlRateHz = [this] (const Parameter& param) {
            const auto controlRateHz  = param.as_double();
            const auto controlPeriodS = 1.0f / controlRateHz;
            if (mPublishTimer) mPublishTimer->cancel();
            mPublishTimer = create_timer(std::chrono::duration<float>(controlPeriodS), [this] () {
                this->publishControlSetpoints();
            });
        };

        const auto onSpacecraftRotInertiaKgM2 = [this] (const Parameter& param) {
            const auto& rotInertiaKgM2 = param.as_double_array();
            mCraftRotInertiaKgM2 =
                Eigen::Vector3d(rotInertiaKgM2[0], rotInertiaKgM2[1], rotInertiaKgM2[2]).cast<float>();
        };

        const auto onRWheelRotInertiaKgM2 = [this] (const Parameter& param) {
            mRWheelRotInertiaKgM2 = static_cast<float>(param.as_double());
        };

        const auto onRWheelMotorConstant = [this] (const Parameter& param) {
            mRWheelMotorConstant = static_cast<float>(param.as_double());
        };

        const auto onRWheelResistanceOhm = [this] (const Parameter& param) {
            mRWheelResistanceOhm = static_cast<float>(param.as_double());
        };

        const auto onRWheelKP = [this] (const Parameter& param) {
            const auto rWheelKP = param.as_double();
            mRWheelControllers[0].setKP(rWheelKP);
            mRWheelControllers[1].setKP(rWheelKP);
            mRWheelControllers[2].setKP(rWheelKP);
        };

        const auto onRWheelKD = [this] (const Parameter& param) {
            const auto rWheelKD = param.as_double();
            mRWheelControllers[0].setKD(rWheelKD);
            mRWheelControllers[1].setKD(rWheelKD);
            mRWheelControllers[2].setKD(rWheelKD);
        };

        const auto controlRateHz = this->get_parameter("control_rate_hz");
        const auto rWheelKP      = this->get_parameter("rwheel_kp");
        const auto rWheelKD      = this->get_parameter("rwheel_kd");

        onControlRateHz(controlRateHz);
        onSpacecraftRotInertiaKgM2(this->get_parameter("spacecraft_rot_inertia_kgm2"));
        onRWheelRotInertiaKgM2(this->get_parameter("rwheel_rot_inertia_kgm2"));
        onRWheelMotorConstant(this->get_parameter("rwheel_motor_constant"));
        onRWheelResistanceOhm(this->get_parameter("rwheel_resistance_ohm"));
        onRWheelKP(rWheelKP);
        onRWheelKD(rWheelKD);

        mParamHandles = {
            mParamSub.add_parameter_callback("control_rate_hz", onControlRateHz),
            mParamSub.add_parameter_callback("spacecraft_rot_inertia_kgm2", onSpacecraftRotInertiaKgM2),
            mParamSub.add_parameter_callback("rwheel_rot_inertia_kgm2", onRWheelRotInertiaKgM2),
            mParamSub.add_parameter_callback("rwheel_motor_constant", onRWheelMotorConstant),
            mParamSub.add_parameter_callback("rwheel_resistance_ohm", onRWheelResistanceOhm),
            mParamSub.add_parameter_callback("rwheel_kp", onRWheelKP),
            mParamSub.add_parameter_callback("rwheel_kd", onRWheelKD),
        };
    }
};

int main (int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControlNode>());
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
