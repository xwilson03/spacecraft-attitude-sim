import adcs.MsgHelpers;
import adcs.Magnetorquer;
import adcs.ReactionWheel;
import adcs.Rigidbody;
import adcs.Spacecraft;

#include <Eigen/Dense>
#include <array>
#include <adcs_msgs/msg/attitude_cmd.hpp>
#include <adcs_msgs/msg/magnetorquer.hpp>
#include <adcs_msgs/msg/reaction_wheel.hpp>
#include <adcs_msgs/msg/rigidbody.hpp>
#include <format>
#include <functional>
#include <string>
#include <utility>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/rclcpp.hpp>

using Eigen::AngleAxisd;
using Eigen::Vector3d;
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
    adcs_msgs::msg::Rigidbody mSpacecraftMsg;
    Publisher<adcs_msgs::msg::Rigidbody>::SharedPtr mSpacecraftPub;

    sensor_msgs::msg::MagneticField mEarthFieldMsg;
    Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mEarthFieldPub;

    std::array<adcs_msgs::msg::ReactionWheel, 3> mRWheelMsgs;
    std::array<Publisher<adcs_msgs::msg::ReactionWheel>::SharedPtr, 3> mRWheelPubs;

    std::array<adcs_msgs::msg::Magnetorquer, 3> mMTorqMsgs;
    std::array<Publisher<adcs_msgs::msg::Magnetorquer>::SharedPtr, 3> mMTorqPubs;
    
    Rigidbody mPlanet;
    Vector3f mPlanetDipole = Vector3f::Zero();
    adcs_msgs::msg::Rigidbody mPlanetMsg;
    Publisher<adcs_msgs::msg::Rigidbody>::SharedPtr mPlanetTFPub;
    

    double mPlanetRadiusM = 0.0;
    double mPlanetGravParamM3S2 = 0.0;
    double mOrbitAltitudeM = 0.0;
    Vector3f mOrbitNormal = Vector3f::Zero();
    double mCraftOrbitPhaseRad = 0.0;

    float mDeltaTime = 0.0f;
    float mTimeScale = 1.0f;
    TimerBase::SharedPtr mTimer;


    void onAttitudeCmd (adcs_msgs::msg::AttitudeCmd::ConstSharedPtr msg) {
        mSpacecraft.rWheelX().actuator().setVoltage(msg->rwheel_voltages[0]);
        mSpacecraft.rWheelY().actuator().setVoltage(msg->rwheel_voltages[1]);
        mSpacecraft.rWheelZ().actuator().setVoltage(msg->rwheel_voltages[2]);
        mSpacecraft.magtorqueX().setDipole(msg->mtorq_dipoles[0]);
        mSpacecraft.magtorqueY().setDipole(msg->mtorq_dipoles[1]);
        mSpacecraft.magtorqueZ().setDipole(msg->mtorq_dipoles[2]);
    }

    Vector3f computePlanetFieldAtCraft () const {

        const Vector3f planetDipoleScene = mPlanet.rotation() * mPlanetDipole;
        const Vector3f craftDeltaPos = mSpacecraft.position() - mPlanet.position();

        const float distToCraft = craftDeltaPos.norm();
        if (distToCraft <= 0.0f) return Vector3f::Zero();
        const Vector3f rHat = craftDeltaPos.normalized();

        // mu0 ~= 4pi * 1e-7
        // B = (mu0 / 4pi) * ( 3 * (m·rHat) * rHat - m ) / r^3
        return 1e-7 * (3.0f * planetDipoleScene.dot(rHat) * rHat - planetDipoleScene) / std::pow(distToCraft, 3);
    }

    void stepCraftOrbit (const float deltaTime) {
        const double orbitRadiusM = mPlanetRadiusM + mOrbitAltitudeM;
        const double orbitRateRadS = std::sqrt(mPlanetGravParamM3S2 / std::pow(orbitRadiusM, 3)); // keplers 3rd law

        mCraftOrbitPhaseRad = std::fmod(mCraftOrbitPhaseRad + orbitRateRadS * deltaTime, 2.0 * std::numbers::pi);

        const Vector3d craftOrbitStartDir = mOrbitNormal.unitOrthogonal().cast<double>();
        const Vector3d craftOrbitCurrentDir = AngleAxisd(mCraftOrbitPhaseRad, mOrbitNormal.cast<double>()) * craftOrbitStartDir;
        mSpacecraft.setPosition(mPlanet.position() + (orbitRadiusM * craftOrbitCurrentDir).cast<float>());
    }

    void publishState () {

        const auto now = this->now();

        adcs::toMsg(mSpacecraft, mSpacecraftMsg);
        mSpacecraftMsg.header.stamp = now;
        mSpacecraftPub->publish(mSpacecraftMsg);

        adcs::toMsg(mSpacecraft.earthFieldCraft(), mEarthFieldMsg);
        mEarthFieldMsg.header.stamp = now;
        mEarthFieldPub->publish(mEarthFieldMsg);

        const std::array rwheels {
            &mSpacecraft.rWheelX(),
            &mSpacecraft.rWheelY(),
            &mSpacecraft.rWheelZ()
        };

        for (int i = 0; i < 3; ++i) {
            adcs::toMsg(*rwheels[i], mRWheelMsgs[i]);
            mRWheelMsgs[i].header.stamp = now;
            mRWheelPubs[i]->publish(mRWheelMsgs[i]);
        }

        const std::array mtorqs {
            &mSpacecraft.magtorqueX(),
            &mSpacecraft.magtorqueY(),
            &mSpacecraft.magtorqueZ()
        };

        for (int i = 0; i < 3; ++i) {
            adcs::toMsg(*mtorqs[i], mMTorqMsgs[i]);
            mMTorqMsgs[i].header.stamp = now;
            mMTorqPubs[i]->publish(mMTorqMsgs[i]);
        }

        adcs::toMsg(mPlanet, mPlanetMsg);
        mPlanetMsg.header.stamp = now;
        mPlanetTFPub->publish(mPlanetMsg);
    }

    void step () {

        const float deltaTime = mDeltaTime * mTimeScale;

        stepCraftOrbit(deltaTime);
        const Vector3f earthField = computePlanetFieldAtCraft();

        mSpacecraft.setEarthFieldCraft(mSpacecraft.rotation().conjugate().matrix() * earthField);
        mSpacecraft.step(deltaTime);
        mPlanet.step(deltaTime);

        publishState();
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
    , mSpacecraftPub(create_publisher<adcs_msgs::msg::Rigidbody>("spacecraft", 10))
    , mEarthFieldPub(create_publisher<sensor_msgs::msg::MagneticField>("earth_field", 10))
    , mPlanetTFPub(create_publisher<adcs_msgs::msg::Rigidbody>("planet", 10))
    {
        int axisNum = 0;
        for (const auto& axis : {"x", "y", "z"}) {
            mRWheelPubs[axisNum] = create_publisher<adcs_msgs::msg::ReactionWheel>(std::format("rwheel/{}", axis), 10);
            mMTorqPubs[axisNum] = create_publisher<adcs_msgs::msg::Magnetorquer>(std::format("mtorq/{}", axis), 10);
            axisNum++;
        }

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
                    param_name == "planet_ang_vel_rad_s" ||
                    param_name == "planet_dipole_am2" ||
                    param_name == "orbit_normal"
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
        this->declare_parameter("sim_time_scale", rclcpp::PARAMETER_DOUBLE);

        this->declare_parameter("spacecraft_rot_inertia_kgm2", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("spacecraft_ang_vel_rad_s", rclcpp::PARAMETER_DOUBLE_ARRAY);

        this->declare_parameter("planet_ang_vel_rad_s", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("planet_dipole_am2", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("planet_radius_m", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("planet_grav_param_m3_s2", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("orbit_altitude_m", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("orbit_normal", rclcpp::PARAMETER_DOUBLE_ARRAY);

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

        const auto onSimTimeScale = [this](const Parameter& param) {
            mTimeScale = param.as_double();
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

        const auto onPlanetDipoleAm2 = [this](const Parameter& param) {
            const auto dipoleAm2 = param.as_double_array();
            mPlanetDipole = Vector3f(
                dipoleAm2[0],
                dipoleAm2[1],
                dipoleAm2[2]
            );
        };

        const auto onPlanetRadiusM = [this](const Parameter& param) {
            mPlanetRadiusM = param.as_double();
            mPlanet.setScale(Vector3f::Constant(mPlanetRadiusM));
        };

        const auto onPlanetGravParamM3S2 = [this](const Parameter& param) {
            mPlanetGravParamM3S2 = param.as_double();
        };

        const auto onOrbitNormal = [this](const Parameter& param) {
            const auto normal = param.as_double_array();
            mOrbitNormal = Vector3f(normal[0], normal[1], normal[2]).normalized();
        };

        const auto onOrbitAltitudeM = [this](const Parameter& param) {
            mOrbitAltitudeM = param.as_double();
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
            { "sim_time_scale",              onSimTimeScale },
            { "spacecraft_rot_inertia_kgm2", onSpacecraftRotInertiaKgM2 },
            { "spacecraft_ang_vel_rad_s",    onSpacecraftAngVelRadS },
            { "planet_ang_vel_rad_s",        onPlanetAngVelRadS },
            { "planet_dipole_am2",           onPlanetDipoleAm2 },
            { "planet_radius_m",             onPlanetRadiusM },
            { "planet_grav_param_m3_s2",     onPlanetGravParamM3S2 },
            { "orbit_altitude_m",            onOrbitAltitudeM },
            { "orbit_normal",                onOrbitNormal },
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

        mPlanet.setRotation( Vector3f(-45.0f, 0.0f, 15.0f) * std::numbers::pi / 180.0f );
    }
};


int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimNode>());
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
