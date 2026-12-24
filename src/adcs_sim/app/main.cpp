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
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <ctime>
#include <format>
#include <functional>
#include <memory>
#include <numbers>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_interfaces/node_parameters_interface.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/parameter_event_handler.hpp>
#include <rclcpp/parameter_value.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp/utilities.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using adcs::Magnetorquer;
using adcs::ReactionWheel;
using adcs::Rigidbody;
using adcs::Spacecraft;
using Eigen::AngleAxisd;
using Eigen::AngleAxisf;
using Eigen::Quaternionf;
using Eigen::Vector3d;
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

using ParamCallback = std::function<void(const Parameter&)>;

constexpr int    kQosDepth          = 10;
constexpr double kNsPerS            = 1e9;
constexpr float  kMu0Over4Pi        = 1e-7f; // mu0 / 4pi
constexpr float  kDipoleFieldFactor = 3.0f;
constexpr float  kDegToRad          = std::numbers::pi_v<float> / 180.0f;
constexpr float  kPlanetTiltXDeg    = -45.0f;
constexpr float  kPlanetTiltZDeg    = 15.0f;

SetParametersResult validateParams (const std::vector<Parameter>& params) {
    SetParametersResult result;
    result.successful = true;

    // Parameters that must be 3-float arrays
    static constexpr std::array vec3Params = {
        std::string_view("spacecraft_rot_inertia_kgm2"),
        std::string_view("spacecraft_attitude_deg"),
        std::string_view("spacecraft_ang_vel_rad_s"),
        std::string_view("planet_ang_vel_rad_s"),
        std::string_view("planet_dipole_am2"),
        std::string_view("orbit_normal"),
    };

    // Validate each parameter
    for (const auto& param : params) {
        const auto& param_name = param.get_name();

        if (std::ranges::contains(vec3Params, param_name)) {
            if (param.as_double_array().size() != 3) {
                result.successful = false;
                result.reason     = std::format("{} must contain exactly 3 elements", param_name);
                return result;
            }
        }
    }

    return result;
}

class SimNode : public Node {

    OnSetParametersCallbackHandle::SharedPtr        mParamValidatorHandle;
    ParameterEventHandler                           mParamSub;
    std::vector<ParameterCallbackHandle::SharedPtr> mParamHandles;

    Subscription<adcs_msgs::msg::AttitudeCmd>::SharedPtr mAttitudeCmdSub;

    Spacecraft                                      mSpacecraft;
    adcs_msgs::msg::Rigidbody                       mSpacecraftMsg;
    Publisher<adcs_msgs::msg::Rigidbody>::SharedPtr mSpacecraftPub;
    Publisher<adcs_msgs::msg::Rigidbody>::SharedPtr mSpacecraftTruthPub;

    sensor_msgs::msg::MagneticField                       mEarthFieldMsg;
    Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mEarthFieldPub;
    Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mEarthFieldTruthPub;

    std::array<adcs_msgs::msg::ReactionWheel, 3>                       mRWheelMsgs;
    std::array<Publisher<adcs_msgs::msg::ReactionWheel>::SharedPtr, 3> mRWheelPubs;
    std::array<Publisher<adcs_msgs::msg::ReactionWheel>::SharedPtr, 3> mRWheelTruthPubs;

    std::array<adcs_msgs::msg::Magnetorquer, 3>                       mMTorqMsgs;
    std::array<Publisher<adcs_msgs::msg::Magnetorquer>::SharedPtr, 3> mMTorqPubs;

    Rigidbody                                       mPlanet;
    Vector3f                                        mPlanetDipole = Vector3f::Zero();
    adcs_msgs::msg::Rigidbody                       mPlanetMsg;
    Publisher<adcs_msgs::msg::Rigidbody>::SharedPtr mPlanetTFPub;

    double   mPlanetRadiusM       = 0.0;
    double   mPlanetGravParamM3S2 = 0.0;
    double   mOrbitAltitudeM      = 0.0;
    double   mCraftOrbitPhaseRad  = 0.0;
    Vector3f mOrbitNormal         = Vector3f::Zero();

    double mCraftAttitudeNoiseFlatRad  = 0.0;
    double mCraftAngVelNoiseFactor     = 0.0;
    double mCraftAngVelNoiseFlatRadS   = 0.0;
    double mCraftEarthFieldNoiseFactor = 0.0;
    double mCraftEarthFieldNoiseFlatT  = 0.0;
    double mRWheelAngVelNoiseFactor    = 0.0;
    double mRWheelAngVelNoiseFlatRadS  = 0.0;

    double                                          mSimTimeS = 0.0;
    Publisher<rosgraph_msgs::msg::Clock>::SharedPtr mClockPub;

    float                mDeltaTime = 0.0f;
    float                mTimeScale = 1.0f;
    TimerBase::SharedPtr mTimer;

    void onAttitudeCmd (const adcs_msgs::msg::AttitudeCmd::ConstSharedPtr& msg) {
        mSpacecraft.rWheelX().actuator().setVoltage(msg->rwheel_voltages[0]);
        mSpacecraft.rWheelY().actuator().setVoltage(msg->rwheel_voltages[1]);
        mSpacecraft.rWheelZ().actuator().setVoltage(msg->rwheel_voltages[2]);
        mSpacecraft.magtorqueX().setDipole(msg->mtorq_dipoles[0]);
        mSpacecraft.magtorqueY().setDipole(msg->mtorq_dipoles[1]);
        mSpacecraft.magtorqueZ().setDipole(msg->mtorq_dipoles[2]);
    }

    Vector3f computePlanetFieldAtCraft () const {

        const Vector3f planetDipoleScene = mPlanet.rotation() * mPlanetDipole;
        const Vector3f craftDeltaPos     = mSpacecraft.position() - mPlanet.position();

        const float distToCraft = craftDeltaPos.norm();
        if (distToCraft <= 0.0f) return Vector3f::Zero();
        const Vector3f rHat = craftDeltaPos.normalized();

        // mu0 ~= 4pi * 1e-7
        // B = (mu0 / 4pi) * ( 3 * (m·rHat) * rHat - m ) / r^3
        return kMu0Over4Pi * (kDipoleFieldFactor * planetDipoleScene.dot(rHat) * rHat - planetDipoleScene) /
               std::pow(distToCraft, 3);
    }

    void stepCraftOrbit (const float deltaTime) {
        const double orbitRadiusM  = mPlanetRadiusM + mOrbitAltitudeM;
        const double orbitRateRadS = std::sqrt(mPlanetGravParamM3S2 / std::pow(orbitRadiusM, 3)); // keplers 3rd law

        mCraftOrbitPhaseRad = std::fmod(mCraftOrbitPhaseRad + orbitRateRadS * deltaTime, 2 * std::numbers::pi);

        const Vector3d craftOrbitStartDir = mOrbitNormal.unitOrthogonal().cast<double>();
        const Vector3d craftOrbitCurrentDir =
            AngleAxisd(mCraftOrbitPhaseRad, mOrbitNormal.cast<double>()) * craftOrbitStartDir;
        mSpacecraft.setPosition(mPlanet.position() + (orbitRadiusM * craftOrbitCurrentDir).cast<float>());
    }

    void publishState () {

        const rclcpp::Time now(mSimTimeS * kNsPerS, RCL_ROS_TIME);

        rosgraph_msgs::msg::Clock clockMsg;
        clockMsg.clock = now;
        mClockPub->publish(clockMsg);

        const std::array rwheels { &mSpacecraft.rWheelX(), &mSpacecraft.rWheelY(), &mSpacecraft.rWheelZ() };

        const std::array mtorqs { &mSpacecraft.magtorqueX(), &mSpacecraft.magtorqueY(), &mSpacecraft.magtorqueZ() };

        // Truth values

        adcs::toMsg(mSpacecraft, mSpacecraftMsg);
        mSpacecraftMsg.header.stamp = now;
        mSpacecraftTruthPub->publish(mSpacecraftMsg);

        adcs::toMsg(mSpacecraft.earthFieldCraft(), mEarthFieldMsg);
        mEarthFieldMsg.header.stamp = now;
        mEarthFieldTruthPub->publish(mEarthFieldMsg);

        for (size_t i = 0; i < 3; ++i) {
            adcs::toMsg(*rwheels.at(i), mRWheelMsgs.at(i));
            mRWheelMsgs.at(i).header.stamp = now;
            mRWheelTruthPubs.at(i)->publish(mRWheelMsgs.at(i));
        }

        for (size_t i = 0; i < 3; ++i) {
            adcs::toMsg(*mtorqs.at(i), mMTorqMsgs.at(i));
            mMTorqMsgs.at(i).header.stamp = now;
            mMTorqPubs.at(i)->publish(mMTorqMsgs.at(i));
        }

        adcs::toMsg(mPlanet, mPlanetMsg);
        mPlanetMsg.header.stamp = now;
        mPlanetTFPub->publish(mPlanetMsg);

        // Noisy Values

        const Vector3f craftAttitudeNoise         = mCraftAttitudeNoiseFlatRad * Vector3f::Random();
        const Vector3f craftAngVelNoiseFactor     = Vector3f::Ones() + mCraftAngVelNoiseFactor * Vector3f::Random();
        const Vector3f craftAngVelNoiseFlat       = mCraftAngVelNoiseFlatRadS * Vector3f::Random();
        const Vector3f craftEarthFieldNoiseFactor = Vector3f::Ones() + mCraftEarthFieldNoiseFactor * Vector3f::Random();
        const Vector3f craftEarthFieldNoiseFlat   = mCraftEarthFieldNoiseFlatT * Vector3f::Random();
        const Vector3f rwheelAngVelNoiseFactor    = Vector3f::Ones() + mRWheelAngVelNoiseFactor * Vector3f::Random();
        const Vector3f rwheelAngVelNoiseFlat      = mRWheelAngVelNoiseFlatRadS * Vector3f::Random();

        const float       craftAttitudeNoiseRad = craftAttitudeNoise.norm();
        const Quaternionf craftAttitudeNoiseRot =
            craftAttitudeNoiseRad > 0.0f
                ? Quaternionf(AngleAxisf(craftAttitudeNoiseRad, craftAttitudeNoise.normalized()))
                : Quaternionf::Identity();

        const Vector3f rwheelAngVel {
            mRWheelMsgs[0].angular_velocity,
            mRWheelMsgs[1].angular_velocity,
            mRWheelMsgs[2].angular_velocity,
        };

        const Quaternionf noisyCraftAttitude = (mSpacecraft.rotation() * craftAttitudeNoiseRot).normalized();
        const Vector3f    noisyCraftAngVel =
            mSpacecraft.angularVelocity().cwiseProduct(craftAngVelNoiseFactor) + craftAngVelNoiseFlat;
        const Vector3f noisyCraftEarthField =
            mSpacecraft.earthFieldCraft().cwiseProduct(craftEarthFieldNoiseFactor) + craftEarthFieldNoiseFlat;
        const Vector3f noisyRWheelAngVel = rwheelAngVel.cwiseProduct(rwheelAngVelNoiseFactor) + rwheelAngVelNoiseFlat;

        adcs::toMsg(noisyCraftAttitude, mSpacecraftMsg.transform.rotation);
        adcs::toMsg(noisyCraftAngVel, mSpacecraftMsg.angular_velocity);
        mSpacecraftPub->publish(mSpacecraftMsg);

        adcs::toMsg(noisyCraftEarthField, mEarthFieldMsg);
        mEarthFieldPub->publish(mEarthFieldMsg);

        for (size_t i = 0; i < 3; ++i) {
            mRWheelMsgs.at(i).angular_velocity = noisyRWheelAngVel(static_cast<std::ptrdiff_t>(i));
            mRWheelPubs.at(i)->publish(mRWheelMsgs.at(i));
        }
    }

    void step () {

        const float deltaTime = mDeltaTime * mTimeScale;

        stepCraftOrbit(deltaTime);
        const Vector3f earthField = computePlanetFieldAtCraft();

        mSpacecraft.setEarthFieldCraft(mSpacecraft.rotation().conjugate().matrix() * earthField);
        mSpacecraft.step(deltaTime);
        mPlanet.step(deltaTime);
        mSimTimeS += deltaTime;

        publishState();
    }

public:
    SimNode ()
    : Node("sim_node")
    , mParamSub(this)
    , mAttitudeCmdSub(
          create_subscription<adcs_msgs::msg::AttitudeCmd>(
              "attitude_cmd",
              kQosDepth,
              [this] (const adcs_msgs::msg::AttitudeCmd::ConstSharedPtr& msg) { this->onAttitudeCmd(msg); }
          )
      )
    , mSpacecraftPub(create_publisher<adcs_msgs::msg::Rigidbody>("spacecraft", kQosDepth))
    , mSpacecraftTruthPub(create_publisher<adcs_msgs::msg::Rigidbody>("spacecraft_truth", kQosDepth))
    , mEarthFieldPub(create_publisher<sensor_msgs::msg::MagneticField>("earth_field", kQosDepth))
    , mEarthFieldTruthPub(create_publisher<sensor_msgs::msg::MagneticField>("earth_field_truth", kQosDepth))
    , mPlanetTFPub(create_publisher<adcs_msgs::msg::Rigidbody>("planet", kQosDepth))
    , mClockPub(create_publisher<rosgraph_msgs::msg::Clock>("clock", rclcpp::ClockQoS())) {
        size_t axisNum = 0;
        for (const auto& axis : { "x", "y", "z" }) {
            mRWheelTruthPubs.at(axisNum) =
                create_publisher<adcs_msgs::msg::ReactionWheel>(std::format("rwheel_truth/{}", axis), kQosDepth);
            mRWheelPubs.at(axisNum) =
                create_publisher<adcs_msgs::msg::ReactionWheel>(std::format("rwheel/{}", axis), kQosDepth);
            mMTorqPubs.at(axisNum) =
                create_publisher<adcs_msgs::msg::Magnetorquer>(std::format("mtorq/{}", axis), kQosDepth);
            axisNum++;
        }

        // Set up parameter validation

        mParamValidatorHandle = this->add_on_set_parameters_callback(validateParams);

        // Declare parameters

        this->declare_parameter("sim_rate_hz", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("sim_time_scale", rclcpp::PARAMETER_DOUBLE);

        this->declare_parameter("craft_attitude_noise_flat_rad", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("craft_ang_vel_noise_factor", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("craft_ang_vel_noise_flat_rad_s", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("craft_earth_field_noise_factor", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("craft_earth_field_noise_flat_t", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_ang_vel_noise_factor", rclcpp::PARAMETER_DOUBLE);
        this->declare_parameter("rwheel_ang_vel_noise_flat_rad_s", rclcpp::PARAMETER_DOUBLE);

        this->declare_parameter("spacecraft_rot_inertia_kgm2", rclcpp::PARAMETER_DOUBLE_ARRAY);
        this->declare_parameter("spacecraft_attitude_deg", rclcpp::PARAMETER_DOUBLE_ARRAY);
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

        const auto onSimRateHz = [this] (const Parameter& param) {
            const auto simRateHz = static_cast<float>(param.as_double());
            mDeltaTime           = 1.0f / simRateHz;
            if (mTimer) mTimer->cancel();
            mTimer = create_timer(std::chrono::duration<float>(mDeltaTime), [this] () { this->step(); });
        };

        const auto onSimTimeScale = [this] (const Parameter& param) {
            mTimeScale = static_cast<float>(param.as_double());
        };

        const auto onCraftAttitudeNoiseFlatRad = [this] (const Parameter& param) {
            mCraftAttitudeNoiseFlatRad = param.as_double();
        };

        const auto onCraftAngVelNoiseFactor = [this] (const Parameter& param) {
            mCraftAngVelNoiseFactor = param.as_double();
        };

        const auto onCraftAngVelNoiseFlatRadS = [this] (const Parameter& param) {
            mCraftAngVelNoiseFlatRadS = param.as_double();
        };

        const auto onCraftEarthFieldNoiseFactor = [this] (const Parameter& param) {
            mCraftEarthFieldNoiseFactor = param.as_double();
        };

        const auto onCraftEarthFieldNoiseFlatT = [this] (const Parameter& param) {
            mCraftEarthFieldNoiseFlatT = param.as_double();
        };

        const auto onRWheelAngVelNoiseFactor = [this] (const Parameter& param) {
            mRWheelAngVelNoiseFactor = param.as_double();
        };

        const auto onRWheelAngVelNoiseFlatRadS = [this] (const Parameter& param) {
            mRWheelAngVelNoiseFlatRadS = param.as_double();
        };

        const auto onSpacecraftRotInertiaKgM2 = [this] (const Parameter& param) {
            const auto&    craftRotInertiaKgM2 = param.as_double_array();
            const Vector3f craftRotInertia {
                static_cast<float>(craftRotInertiaKgM2[0]),
                static_cast<float>(craftRotInertiaKgM2[1]),
                static_cast<float>(craftRotInertiaKgM2[2]),
            };
            mSpacecraft.setRotationalInertia(craftRotInertia);
        };

        const auto onSpacecraftAttitudeDeg = [this] (const Parameter& param) {
            const auto&    craftAttitudeDeg = param.as_double_array();
            const Vector3f craftAttitude {
                static_cast<float>(craftAttitudeDeg[0]),
                static_cast<float>(craftAttitudeDeg[1]),
                static_cast<float>(craftAttitudeDeg[2]),
            };
            mSpacecraft.setRotation(craftAttitude * kDegToRad);
        };

        const auto onSpacecraftAngVelRadS = [this] (const Parameter& param) {
            const auto&    craftAngVelRadS = param.as_double_array();
            const Vector3f craftAngVel {
                static_cast<float>(craftAngVelRadS[0]),
                static_cast<float>(craftAngVelRadS[1]),
                static_cast<float>(craftAngVelRadS[2]),
            };
            mSpacecraft.setAngularVelocity(craftAngVel);
        };

        const auto onPlanetAngVelRadS = [this] (const Parameter& param) {
            const auto&    planetAngVelRadS = param.as_double_array();
            const Vector3f planetAngVel {
                static_cast<float>(planetAngVelRadS[0]),
                static_cast<float>(planetAngVelRadS[1]),
                static_cast<float>(planetAngVelRadS[2]),
            };
            mPlanet.setAngularVelocity(planetAngVel);
        };

        const auto onPlanetDipoleAm2 = [this] (const Parameter& param) {
            const auto& dipoleAm2 = param.as_double_array();
            mPlanetDipole         = Vector3d(dipoleAm2[0], dipoleAm2[1], dipoleAm2[2]).cast<float>();
        };

        const auto onPlanetRadiusM = [this] (const Parameter& param) {
            mPlanetRadiusM = param.as_double();
            mPlanet.setScale(Vector3f::Constant(static_cast<float>(mPlanetRadiusM)));
        };

        const auto onPlanetGravParamM3S2 = [this] (const Parameter& param) {
            mPlanetGravParamM3S2 = param.as_double();
        };

        const auto onOrbitNormal = [this] (const Parameter& param) {
            const auto& normal = param.as_double_array();
            mOrbitNormal       = Vector3d(normal[0], normal[1], normal[2]).cast<float>().normalized();
        };

        const auto onOrbitAltitudeM = [this] (const Parameter& param) { mOrbitAltitudeM = param.as_double(); };

        const auto onRWheelRotInertiaKgM2 = [this] (const Parameter& param) {
            unsigned axis = 0;
            for (auto* rwheel : { &mSpacecraft.rWheelX(), &mSpacecraft.rWheelY(), &mSpacecraft.rWheelZ() })
                rwheel->setRotationalInertia(axis++, param.as_double());
        };

        const auto onRWheelMaxVoltageV = [this] (const Parameter& param) {
            for (auto* rwheel : { &mSpacecraft.rWheelX(), &mSpacecraft.rWheelY(), &mSpacecraft.rWheelZ() })
                rwheel->actuator().setMaxVoltage(param.as_double());
        };

        const auto onRWheelMaxCurrentA = [this] (const Parameter& param) {
            for (auto* rwheel : { &mSpacecraft.rWheelX(), &mSpacecraft.rWheelY(), &mSpacecraft.rWheelZ() })
                rwheel->actuator().setMaxCurrent(param.as_double());
        };

        const auto onRWheelResistanceOhm = [this] (const Parameter& param) {
            for (auto* rwheel : { &mSpacecraft.rWheelX(), &mSpacecraft.rWheelY(), &mSpacecraft.rWheelZ() })
                rwheel->actuator().setResistance(param.as_double());
        };

        const auto onRWheelMotorConstant = [this] (const Parameter& param) {
            for (auto* rwheel : { &mSpacecraft.rWheelX(), &mSpacecraft.rWheelY(), &mSpacecraft.rWheelZ() })
                rwheel->actuator().setMotorConstant(param.as_double());
        };

        const auto onMTorqMaxVoltageV = [this] (const Parameter& param) {
            for (auto* mtorq : { &mSpacecraft.magtorqueX(), &mSpacecraft.magtorqueY(), &mSpacecraft.magtorqueZ() })
                mtorq->setMaxVoltage(param.as_double());
        };

        const auto onMTorqResistanceOhm = [this] (const Parameter& param) {
            for (auto* mtorq : { &mSpacecraft.magtorqueX(), &mSpacecraft.magtorqueY(), &mSpacecraft.magtorqueZ() })
                mtorq->setResistance(param.as_double());
        };

        const auto onMTorqInductanceH = [this] (const Parameter& param) {
            for (auto* mtorq : { &mSpacecraft.magtorqueX(), &mSpacecraft.magtorqueY(), &mSpacecraft.magtorqueZ() })
                mtorq->setInductance(param.as_double());
        };

        const auto onMTorqDipolePerAmpAm2 = [this] (const Parameter& param) {
            for (auto* mtorq : { &mSpacecraft.magtorqueX(), &mSpacecraft.magtorqueY(), &mSpacecraft.magtorqueZ() })
                mtorq->setDipolePerAmp(param.as_double());
        };

        // Apply parameters, subscribe to updates

        const std::vector<std::pair<std::string, ParamCallback>> paramCallbacks {
            { "sim_rate_hz", onSimRateHz },
            { "sim_time_scale", onSimTimeScale },
            { "craft_attitude_noise_flat_rad", onCraftAttitudeNoiseFlatRad },
            { "craft_ang_vel_noise_factor", onCraftAngVelNoiseFactor },
            { "craft_ang_vel_noise_flat_rad_s", onCraftAngVelNoiseFlatRadS },
            { "craft_earth_field_noise_factor", onCraftEarthFieldNoiseFactor },
            { "craft_earth_field_noise_flat_t", onCraftEarthFieldNoiseFlatT },
            { "rwheel_ang_vel_noise_factor", onRWheelAngVelNoiseFactor },
            { "rwheel_ang_vel_noise_flat_rad_s", onRWheelAngVelNoiseFlatRadS },
            { "spacecraft_rot_inertia_kgm2", onSpacecraftRotInertiaKgM2 },
            { "spacecraft_attitude_deg", onSpacecraftAttitudeDeg },
            { "spacecraft_ang_vel_rad_s", onSpacecraftAngVelRadS },
            { "planet_ang_vel_rad_s", onPlanetAngVelRadS },
            { "planet_dipole_am2", onPlanetDipoleAm2 },
            { "planet_radius_m", onPlanetRadiusM },
            { "planet_grav_param_m3_s2", onPlanetGravParamM3S2 },
            { "orbit_altitude_m", onOrbitAltitudeM },
            { "orbit_normal", onOrbitNormal },
            { "rwheel_rot_inertia_kgm2", onRWheelRotInertiaKgM2 },
            { "rwheel_max_voltage_v", onRWheelMaxVoltageV },
            { "rwheel_max_current_a", onRWheelMaxCurrentA },
            { "rwheel_resistance_ohm", onRWheelResistanceOhm },
            { "rwheel_motor_constant", onRWheelMotorConstant },
            { "mtorq_max_voltage_v", onMTorqMaxVoltageV },
            { "mtorq_resistance_ohm", onMTorqResistanceOhm },
            { "mtorq_inductance_h", onMTorqInductanceH },
            { "mtorq_dipole_per_amp_am2", onMTorqDipolePerAmpAm2 }
        };

        for (const auto& [name, callback] : paramCallbacks) {
            callback(this->get_parameter(name));
            mParamHandles.push_back(mParamSub.add_parameter_callback(name, callback));
        }

        // Non-parameterized initialization

        std::srand(std::time(nullptr));

        mPlanet.setRotation(Vector3f(kPlanetTiltXDeg, 0.0f, kPlanetTiltZDeg) * kDegToRad);
    }
};

int main (int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimNode>());
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
