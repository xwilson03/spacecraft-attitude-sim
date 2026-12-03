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
#include <rclcpp/node.hpp>
#include <rclcpp/rclcpp.hpp>

using Eigen::Vector3f;
using adcs::Magnetorquer;
using adcs::ReactionWheel;
using adcs::Rigidbody;
using adcs::Spacecraft;
using rclcpp::Node;
using rclcpp::Publisher;
using rclcpp::Subscription;
using rclcpp::TimerBase;


class SimNode : public Node {

    Subscription<adcs_msgs::msg::AttitudeCmd>::SharedPtr mAttitudeCmdSub;

    Spacecraft mSpacecraft;
    adcs_msgs::msg::Spacecraft mSpacecraftMsg;
    Publisher<adcs_msgs::msg::Spacecraft>::SharedPtr mSpacecraftPub;
    
    Rigidbody mPlanet;
    adcs_msgs::msg::Rigidbody mPlanetMsg;
    Publisher<adcs_msgs::msg::Rigidbody>::SharedPtr mPlanetTFPub;
    
    float mAbsoluteTime = 0.0f;
    const float mDeltaTime = 0.001f;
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
    , mAttitudeCmdSub(create_subscription<adcs_msgs::msg::AttitudeCmd>(
        "adcs/cmd/attitude", 10, [this](adcs_msgs::msg::AttitudeCmd::ConstSharedPtr msg) {
            this->onAttitudeCmd(msg);
        }
    ))
    , mSpacecraftPub(create_publisher<adcs_msgs::msg::Spacecraft>("adcs/spacecraft", 10))
    , mPlanetTFPub(create_publisher<adcs_msgs::msg::Rigidbody>("adcs/planet", 10))
    , mTimer(create_timer(std::chrono::duration<float>(mDeltaTime), [this]() { this->step(); }))
    {
        const float& pi = std::numbers::pi_v<float>;

        mSpacecraft.setRotationalInertia( Vector3f(4454.7f, 4061.2f, 5967.6f) ); // kgm^2. Galileo's pre-launch values (https://arxiv.org/pdf/gr-qc/0104064 section F.1)
        mSpacecraft.setAngularVelocity( Vector3f(pi / 10.0f, 0.01f, 0.01f) );    // rad/s. Galileo spun at 3rpm around its major axis; we'll spin around the intermediate.

        mPlanet.setRotation( Vector3f(-45.0f, 0.0f, 15.0f) * pi / 180.0f );
        mPlanet.setPosition( Vector3f(5.5f, 4.0f, 4.5f) );
        mPlanet.setAngularVelocity( Vector3f(0.f, -0.01f, 0.0f) );

        std::map<
            unsigned,
            std::reference_wrapper<ReactionWheel>
        > rwheels {
            { 0u, mSpacecraft.rWheelX() },
            { 1u, mSpacecraft.rWheelY() },
            { 2u, mSpacecraft.rWheelZ() }
        };

        for (auto& [axis, rwheel_ref] : rwheels) {
            rwheel_ref.get().setRotationalInertia(axis, 0.05f);
            rwheel_ref.get().actuator().setMaxVoltage(24.0f);
            rwheel_ref.get().actuator().setMaxCurrent(5.0f);
            rwheel_ref.get().actuator().setResistance(0.5f);
            rwheel_ref.get().actuator().setMotorConstant(0.1f);
        }

        std::vector<
            std::reference_wrapper<Magnetorquer>
        > mtorqs {
            mSpacecraft.magtorqueX(),
            mSpacecraft.magtorqueY(),
            mSpacecraft.magtorqueZ()
        };

        for (auto& mtorq_ref : mtorqs) {
            mtorq_ref.get().setMaxVoltage(24.0f);
            mtorq_ref.get().setResistance(100.0f);
            mtorq_ref.get().setInductance(1.0f);
            mtorq_ref.get().setDipolePerAmp(100.0f);
        }

    }
};


int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimNode>());
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
