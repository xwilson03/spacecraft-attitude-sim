module;
#include <Eigen/Dense>
export module adcs.Spacecraft;

import adcs.Magnetorquer;
import adcs.ReactionWheel;
import adcs.Rigidbody;

using adcs::Magnetorquer;
using adcs::ReactionWheel;
using adcs::Rigidbody;
using Eigen::AngleAxisf;
using Eigen::Quaternionf;
using Eigen::Vector3f;

export namespace adcs {

class Spacecraft : public Rigidbody {

    Vector3f      mEarthFieldCraft = Vector3f::Zero();
    ReactionWheel mRWheelX;
    ReactionWheel mRWheelY;
    ReactionWheel mRWheelZ;
    Magnetorquer  mMagtorqueX;
    Magnetorquer  mMagtorqueY;
    Magnetorquer  mMagtorqueZ;

public:
    [[nodiscard]] const auto& earthFieldCraft () const { return mEarthFieldCraft; }
    [[nodiscard]] const auto& rWheelX () const { return mRWheelX; }
    [[nodiscard]] auto&       rWheelX () { return mRWheelX; }
    [[nodiscard]] const auto& rWheelY () const { return mRWheelY; }
    [[nodiscard]] auto&       rWheelY () { return mRWheelY; }
    [[nodiscard]] const auto& rWheelZ () const { return mRWheelZ; }
    [[nodiscard]] auto&       rWheelZ () { return mRWheelZ; }
    [[nodiscard]] const auto& magtorqueX () const { return mMagtorqueX; }
    [[nodiscard]] auto&       magtorqueX () { return mMagtorqueX; }
    [[nodiscard]] const auto& magtorqueY () const { return mMagtorqueY; }
    [[nodiscard]] auto&       magtorqueY () { return mMagtorqueY; }
    [[nodiscard]] const auto& magtorqueZ () const { return mMagtorqueZ; }
    [[nodiscard]] auto&       magtorqueZ () { return mMagtorqueZ; }

    void setEarthFieldCraft (const Vector3f& earthFieldCraft) { mEarthFieldCraft = earthFieldCraft; }

    void step (const float deltaTime) {

        if (deltaTime == 0.0f) return;

        // Step rwheels, track delta momentum for exchanging with craft
        const Vector3f rwheelPreStepAngularMomentum(
            mRWheelX.rigidbody().angularMomentum().x(),
            mRWheelY.rigidbody().angularMomentum().y(),
            mRWheelZ.rigidbody().angularMomentum().z()
        );

        mRWheelX.step(deltaTime);
        mRWheelY.step(deltaTime);
        mRWheelZ.step(deltaTime);

        const Vector3f rwheelPostStepAngularMomentum(
            mRWheelX.rigidbody().angularMomentum().x(),
            mRWheelY.rigidbody().angularMomentum().y(),
            mRWheelZ.rigidbody().angularMomentum().z()
        );

        const Vector3f rwheelDeltaAngularMomentum = rwheelPostStepAngularMomentum - rwheelPreStepAngularMomentum;

        // Step magtorques, track impulse for updating craft momentum
        const Vector3f magtorqueDipoles {
            mMagtorqueX.step(deltaTime),
            mMagtorqueY.step(deltaTime),
            mMagtorqueZ.step(deltaTime),
        };
        const Vector3f magtorqueImpulse = magtorqueDipoles.cross(mEarthFieldCraft);

        setAngularMomentum(angularMomentum() + -rwheelDeltaAngularMomentum + magtorqueImpulse);
        Rigidbody::step(deltaTime, rwheelPostStepAngularMomentum);
    }
};

} // namespace adcs
