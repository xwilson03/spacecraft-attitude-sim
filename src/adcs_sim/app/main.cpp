import adcs.MsgHelpers;
import adcs.Magnetorquer;
import adcs.ReactionWheel;
import adcs.Rigidbody;
import adcs.Spacecraft;

#include <Eigen/Dense>
#include <adcs_msgs/msg/attitude_cmd.hpp>
#include <adcs_msgs/msg/magnetorquer.hpp>
#include <adcs_msgs/msg/reaction_wheel.hpp>
#include <adcs_msgs/msg/rigidbody.hpp>
#include <adcs_msgs/msg/spacecraft.hpp>
#include <format>
#include <functional>
#include <string>
#include <utility>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/rclcpp.hpp>

using Eigen::Vector3f;
using adcs::Magnetorquer;
using adcs::ReactionWheel;
using adcs::Rigidbody;
using adcs::Spacecraft;
using rcl_interfaces::msg::SetParametersResult;
using rclcpp::Node;
using rclcpp::Parameter;
using rclcpp::ParameterCallbackHandle;
using rclcpp::ParameterEventHandler;
using rclcpp::Publisher;
using rclcpp::Subscription;
using rclcpp::TimerBase;
using rclcpp::node_interfaces::OnSetParametersCallbackHandle;


class SimNode : public Node {

    OnSetParametersCallbackHandle::SharedPtr mParamValidatorHandle;
    ParameterEventHandler mParamSub;
    std::vector<ParameterCallbackHandle::SharedPtr> mParamHandles;

    Subscription<adcs_msgs::msg::AttitudeCmd>::SharedPtr mAttitudeCmdSub;

    Spacecraft mSpacecraft;
    adcs_msgs::msg::Spacecraft mSpacecraftMsg;
    Publisher<adcs_msgs::msg::Spacecraft>::SharedPtr mSpacecraftPub;
    
    Rigidbody mPlanet;
    adcs_msgs::msg::Rigidbody mPlanetMsg;
    Publisher<adcs_msgs::msg::Rigidbody>::SharedPtr mPlanetTFPub;
    
    float mAbsoluteTime = 0.0f;
    float mDeltaTime = 0.0f;
    TimerBase::SharedPtr mTimer;


    void onAttitudeCmd (adcs_msgs::msg::AttitudeCmd::ConstSharedPtr msg) {
        mSpacecraft.rWheelX().actuator().setVoltage(msg->rwheel_voltages[0]);
        mSpacecraft.rWheelY().actuator().setVoltage(msg->rwheel_voltages[1]);
        mSpacecraft.rWheelZ().actuator().setVoltage(msg->rwheel_voltages[2]);
        mSpacecraft.magtorqueX().setDipole(msg->mtorq_dipoles[0]);
        mSpacecraft.magtorqueY().setDipole(msg->mtorq_dipoles[1]);
        mSpacecraft.magtorqueZ().setDipole(msg->mtorq_dipoles[2]);
    }

    void step () {

        mAbsoluteTime += mDeltaTime;

        const float orbitalRate = 2.0f * M_PI / 5400.0f; // rad/s, estimated 90 minute orbit
        const Vector3f earthField = 30e-6f * Vector3f(std::cos(orbitalRate * mAbsoluteTime), std::sin(orbitalRate * mAbsoluteTime), 0.0f);

        mSpacecraft.setEarthFieldCraft(mSpacecraft.rotation().conjugate().matrix() * earthField);
        mSpacecraft.step(mDeltaTime);
        mPlanet.step(mDeltaTime);

        adcs::toMsg(mSpacecraft, mSpacecraftMsg);
        mSpacecraftPub->publish(mSpacecraftMsg);

        adcs::toMsg(mPlanet, mPlanetMsg);
        mPlanetTFPub->publish(mPlanetMsg);
    }

public:

    SimNode()
    : Node("sim_node")
    , mParamSub(this)
    , mAttitudeCmdSub(create_subscription<adcs_msgs::msg::AttitudeCmd>(
        "attitude_cmd", 10, [this](adcs_msgs::msg::AttitudeCmd::ConstSharedPtr msg) {
            this->onAttitudeCmd(msg);
        }
    ))
    , mSpacecraftPub(create_publisher<adcs_msgs::msg::Spacecraft>("spacecraft", 10))
    , mPlanetTFPub(create_publisher<adcs_msgs::msg::Rigidbody>("planet", 10))
    {

        // Set up parameter validation

        const auto validateParams = [](const std::vector<Parameter>& params) {
            SetParametersResult result;
            result.successful = true;

            // Validate each parameter
            for (const auto& param : params) {
                const auto param_name = param.get_name();

                // 3-float arrays
                if (
                    param_name == "spacecraft_rot_inertia_kgm2" ||
                    param_name == "spacecraft_ang_vel_rad_s" ||
                    param_name == "planet_ang_vel_rad_s"
                ) {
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

        this->declare_parameter("sim_rate_hz", rclcpp::PARAMETER_DOUBLE);

        this->declare_parameter("spacecraft_rot_inertia_kgm2", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("spacecraft_ang_vel_rad_s", rclcpp::PARAMETER_DOUBLE_ARRAY);

        this->declare_parameter("planet_ang_vel_rad_s", rclcpp::PARAMETER_DOUBLE_ARRAY);

        this->declare_parameter("rwheel_rot_inertia_kgm2", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_max_voltage_v", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_max_current_a", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_resistance_ohm", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_motor_constant", rclcpp::PARAMETER_DOUBLE);

        this->declare_parameter("mtorq_max_voltage_v", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("mtorq_resistance_ohm", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("mtorq_inductance_h", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("mtorq_dipole_per_amp_am2", rclcpp::PARAMETER_DOUBLE);


        // Set up parameter callbacks

        const auto onSimRateHz = [this](const Parameter& param) {
            const auto simRateHz = param.as_double();
            mDeltaTime = 1.0f / simRateHz;
            if (mTimer) mTimer->cancel();
            mTimer = create_timer(
                std::chrono::duration<float>(mDeltaTime),
                [this]() { this->step(); }
            );
        };

        const auto onSpacecraftRotInertiaKgM2 = [this](const Parameter& param) {
            const auto rotInertiaKgM2 = param.as_double_array();
            mSpacecraft.setRotationalInertia( Vector3f(
                rotInertiaKgM2[0],
                rotInertiaKgM2[1],
                rotInertiaKgM2[2]
            ));
        };

        const auto onSpacecraftAngVelRadS = [this](const Parameter& param) {
            const auto angVelRadS = param.as_double_array();
            mSpacecraft.setAngularVelocity( Vector3f(
                angVelRadS[0],
                angVelRadS[1],
                angVelRadS[2]
            ));
        };

        const auto onPlanetAngVelRadS = [this](const Parameter& param) {
            const auto angVelRadS = param.as_double_array();
            mPlanet.setAngularVelocity( Vector3f(
                angVelRadS[0],
                angVelRadS[1],
                angVelRadS[2]
            ));
        };

        const auto onRWheelRotInertiaKgM2 = [this](const Parameter& param) {
            unsigned axis = 0;
            for (auto* rwheel : {
                    &mSpacecraft.rWheelX(),
                    &mSpacecraft.rWheelY(),
                    &mSpacecraft.rWheelZ()
            })
                rwheel->setRotationalInertia(axis++, param.as_double());
        };

        const auto onRWheelMaxVoltageV = [this](const Parameter& param) {
            for (auto* rwheel : {
                    &mSpacecraft.rWheelX(),
                    &mSpacecraft.rWheelY(),
                    &mSpacecraft.rWheelZ()
            })
                rwheel->actuator().setMaxVoltage(param.as_double());
        };

        const auto onRWheelMaxCurrentA = [this](const Parameter& param) {
            for (auto* rwheel : {
                    &mSpacecraft.rWheelX(),
                    &mSpacecraft.rWheelY(),
                    &mSpacecraft.rWheelZ()
            })
                rwheel->actuator().setMaxCurrent(param.as_double());
        };

        const auto onRWheelResistanceOhm = [this](const Parameter& param) {
            for (auto* rwheel : {
                    &mSpacecraft.rWheelX(),
                    &mSpacecraft.rWheelY(),
                    &mSpacecraft.rWheelZ()
            })
                rwheel->actuator().setResistance(param.as_double());
        };

        const auto onRWheelMotorConstant = [this](const Parameter& param) {
            for (auto* rwheel : {
                    &mSpacecraft.rWheelX(),
                    &mSpacecraft.rWheelY(),
                    &mSpacecraft.rWheelZ()
            })
                rwheel->actuator().setMotorConstant(param.as_double());
        };

        const auto onMTorqMaxVoltageV = [this](const Parameter& param) {
            for (auto* mtorq : {
                    &mSpacecraft.magtorqueX(),
                    &mSpacecraft.magtorqueY(),
                    &mSpacecraft.magtorqueZ()
            })
                mtorq->setMaxVoltage(param.as_double());
        };

        const auto onMTorqResistanceOhm = [this](const Parameter& param) {
            for (auto* mtorq : {
                    &mSpacecraft.magtorqueX(),
                    &mSpacecraft.magtorqueY(),
                    &mSpacecraft.magtorqueZ()
            })
                mtorq->setResistance(param.as_double());
        };

        const auto onMTorqInductanceH = [this](const Parameter& param) {
            for (auto* mtorq : {
                    &mSpacecraft.magtorqueX(),
                    &mSpacecraft.magtorqueY(),
                    &mSpacecraft.magtorqueZ()
            })
                mtorq->setInductance(param.as_double());
        };

        const auto onMTorqDipolePerAmpAm2 = [this](const Parameter& param) {
            for (auto* mtorq : {
                    &mSpacecraft.magtorqueX(),
                    &mSpacecraft.magtorqueY(),
                    &mSpacecraft.magtorqueZ()
            })
                mtorq->setDipolePerAmp(param.as_double());
        };


        // Apply parameters, subscribe to updates

        const std::vector<std::pair<
            std::string,
            std::function<void(const Parameter&)>
        >> paramCallbacks {
            { "sim_rate_hz",                 onSimRateHz },
            { "spacecraft_rot_inertia_kgm2", onSpacecraftRotInertiaKgM2 },
            { "spacecraft_ang_vel_rad_s",    onSpacecraftAngVelRadS },
            { "planet_ang_vel_rad_s",        onPlanetAngVelRadS },
            { "rwheel_rot_inertia_kgm2",     onRWheelRotInertiaKgM2 },
            { "rwheel_max_voltage_v",        onRWheelMaxVoltageV },
            { "rwheel_max_current_a",        onRWheelMaxCurrentA },
            { "rwheel_resistance_ohm",       onRWheelResistanceOhm },
            { "rwheel_motor_constant",       onRWheelMotorConstant },
            { "mtorq_max_voltage_v",         onMTorqMaxVoltageV },
            { "mtorq_resistance_ohm",        onMTorqResistanceOhm },
            { "mtorq_inductance_h",          onMTorqInductanceH },
            { "mtorq_dipole_per_amp_am2",    onMTorqDipolePerAmpAm2 }
        };

        for (const auto& [name, callback] : paramCallbacks) {
            callback(this->get_parameter(name));
            mParamHandles.push_back(mParamSub.add_parameter_callback(name, callback));
        }


        // Non-parameterized initialization

        mPlanet.setRotation( Vector3f(-45.0f, 0.0f, 15.0f) * std::numbers::pi_v<float> / 180.0f );
        mPlanet.setPosition( Vector3f(5.5f, 4.0f, 4.5f) );
    }
};


int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimNode>());
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
