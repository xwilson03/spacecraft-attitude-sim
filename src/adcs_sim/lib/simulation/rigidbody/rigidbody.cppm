module;
#include <Eigen/Dense>
#include <ostream>
export module adcs.Rigidbody;

import adcs.Transform;

using adcs::Transform;
using Eigen::AngleAxisf;
using Eigen::Quaternionf;
using Eigen::Vector3f;

export namespace adcs {

class Rigidbody : public Transform {

    static constexpr float kRk4MidWeight = 2.0f;
    static constexpr float kRk4Divisor   = 6.0f;

    Vector3f mAngularVelocity = Vector3f::Zero();
    Vector3f mTorque          = Vector3f::Zero();
    Vector3f mRotationalInertia;

    [[nodiscard]] Vector3f computeAngularAcceleration (
        const Vector3f& initialVelocity, const Vector3f& internalMomentum
    ) const {
        const Vector3f L = initialVelocity.cwiseProduct(mRotationalInertia) + internalMomentum;
        return (mTorque - initialVelocity.cross(L)).cwiseQuotient(mRotationalInertia);
    }

public:
    Rigidbody ()
    : Transform()
    , mRotationalInertia(
          scale().y() * scale().y() + scale().z() * scale().z(),
          scale().x() * scale().x() + scale().z() * scale().z(),
          scale().x() * scale().x() + scale().y() * scale().y()
      ) {};

    [[nodiscard]] const auto& angularVelocity () const { return mAngularVelocity; }
    [[nodiscard]] const auto& torque () const { return mTorque; }
    [[nodiscard]] const auto& rotationalInertia () const { return mRotationalInertia; }
    [[nodiscard]] auto angularMomentum () const { return Vector3f(mAngularVelocity.cwiseProduct(mRotationalInertia)); }

    void setAngularVelocity (const auto& aAngularVelocity) { mAngularVelocity = aAngularVelocity; }
    void setTorque (const auto& aTorque) { mTorque = aTorque; }
    void setRotationalInertia (const auto& aRotationalInertia) { mRotationalInertia = aRotationalInertia; }
    void setAngularMomentum (const auto& aAngularMomentum) {
        mAngularVelocity = aAngularMomentum.cwiseQuotient(mRotationalInertia);
    }

    void step (const float deltaTime, const Vector3f& internalMomentum = Vector3f::Zero()) {

        if (deltaTime == 0.0f) return;

        // Update angular velocity (RK4)
        const Vector3f k1 = computeAngularAcceleration(mAngularVelocity, internalMomentum);
        const Vector3f k2 = computeAngularAcceleration(mAngularVelocity + 0.5f * deltaTime * k1, internalMomentum);
        const Vector3f k3 = computeAngularAcceleration(mAngularVelocity + 0.5f * deltaTime * k2, internalMomentum);
        const Vector3f k4 = computeAngularAcceleration(mAngularVelocity + deltaTime * k3, internalMomentum);

        mAngularVelocity += deltaTime / kRk4Divisor * (k1 + kRk4MidWeight * k2 + kRk4MidWeight * k3 + k4);
        mTorque.setZero();

        // Update cube orientation
        const float angle = mAngularVelocity.norm() * deltaTime;
        if (angle <= 0.0f) return;

        const Quaternionf newRotation = rotation() * Quaternionf(AngleAxisf(angle, mAngularVelocity.normalized()));
        setRotation(newRotation.normalized());
    }

    friend std::ostream& operator<< (std::ostream& ostream, const Rigidbody& instance) {
        // clang-format off
        return ostream
            << static_cast<const Transform&>(instance)
            << "Angular Velocity: " << instance.angularVelocity() << "\n"
            << "Torque: " << instance.torque() << "\n"
            << "Rotational Inertia: " << instance.rotationalInertia() << "\n";
        // clang-format on
    }
};

} // namespace adcs
