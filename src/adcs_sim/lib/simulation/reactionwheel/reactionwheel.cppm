module;
#include <Eigen/Dense>
#include <iostream>
#include <limits>
export module adcs.ReactionWheel;

import adcs.Actuator;
import adcs.Rigidbody;

using adcs::Actuator;
using adcs::Rigidbody;
using Eigen::Vector3f;

export namespace adcs {

class ReactionWheel {

    // Properties
    float    mRotationalInertia = 0.0f;
    unsigned mAxis              = 0u;

    // State
    Rigidbody mRigidbody;
    Actuator  mActuator;

public:
    [[nodiscard]] auto        rotationalInertia () const { return mRotationalInertia; }
    [[nodiscard]] auto        axis () const { return mAxis; }
    [[nodiscard]] const auto& rigidbody () const { return mRigidbody; }
    [[nodiscard]] auto&       rigidbody () { return mRigidbody; }
    [[nodiscard]] const auto& actuator () const { return mActuator; }
    [[nodiscard]] auto&       actuator () { return mActuator; }

    void setRotationalInertia (const auto axis, const auto rotationalInertia) {
        mAxis              = axis;
        mRotationalInertia = rotationalInertia;

        // Using zero breaks division by J, e.g. Rigidbody::computeAngularAcceleration
        const float epsilon = std::numeric_limits<float>::epsilon();
        Vector3f    J(epsilon, epsilon, epsilon);
        J(mAxis) = mRotationalInertia;
        mRigidbody.setRotationalInertia(J);
    }

    void step (const float deltaTime) {
        if (deltaTime == 0.0f) return;

        const auto actuatorImpulse = mActuator.step(deltaTime, mRigidbody.angularVelocity()(mAxis), mRotationalInertia);

        Vector3f torque = Vector3f::Zero();
        torque(mAxis)   = actuatorImpulse / deltaTime;
        mRigidbody.setTorque(torque);
        mRigidbody.step(deltaTime);
    }

    friend std::ostream& operator<< (std::ostream& ostream, const ReactionWheel& instance) {
        // clang-format off
        return ostream
            << "Rotational Inertia: " << instance.mRotationalInertia << "\n"
            << "Rigidbody: " << "\n"
            << instance.mRigidbody
            << "Actuator: " << "\n"
            << instance.mActuator;
        // clang-format on
    }
};

} // namespace adcs
