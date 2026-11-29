module;
#include <Eigen/Dense>
#include <format>
#include <iostream>
#include <source_location>
export module adcs.ReactionWheel;

import adcs.Actuator;
import adcs.Rigidbody;

using Eigen::Vector3f;
using adcs::Actuator;
using adcs::Rigidbody;


export namespace adcs {

class ReactionWheel {

    // Properties
    float mRotationalInertia = 0.0f;
    unsigned mAxis = 0u;

    // State
    Rigidbody mRigidbody;
    Actuator mActuator;

public:
    auto        rotationalInertia () const { return mRotationalInertia; }
    auto        axis              () const { return mAxis;              }
    const auto& rigidbody         () const { return mRigidbody;         }
    auto&       rigidbody         ()       { return mRigidbody;         }
    const auto& actuator          () const { return mActuator;          }
    auto&       actuator          ()       { return mActuator;          }

    void setRotationalInertia (const auto axis, const auto rotationalInertia) {
        mAxis = axis;
        mRotationalInertia = rotationalInertia;

        // Using zero breaks division by J, e.g. Rigidbody::computeAngularAcceleration
        const float epsilon = std::numeric_limits<float>::epsilon();
        Vector3f J (epsilon, epsilon, epsilon);
        J(mAxis) = mRotationalInertia;
        mRigidbody.setRotationalInertia(J);
    }

    void step (const float deltaTime) {
        if (deltaTime == 0.0f) return;

        const auto actuatorImpulse = mActuator.step(
            deltaTime,
            mRigidbody.angularVelocity()(mAxis),
            mRotationalInertia
        );

        Vector3f torque = Vector3f::Zero();
        torque(mAxis) = actuatorImpulse / deltaTime;
        mRigidbody.setTorque(torque);
        mRigidbody.step(deltaTime);
    }

    friend std::ostream& operator<< (std::ostream& ostream, const ReactionWheel& instance) {
        return ostream
            << "Rotational Inertia: " << instance.mRotationalInertia << "\n"
            << "Rigidbody: " << "\n"
            << instance.mRigidbody
            << "Actuator: " << "\n"
            << instance.mActuator;
    }
};

} // export namespace adcs
