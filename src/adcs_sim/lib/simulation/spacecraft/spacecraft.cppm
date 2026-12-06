module;
#include <Eigen/Dense>
export module adcs.Spacecraft;

import adcs.Magnetorquer;
import adcs.ReactionWheel;
import adcs.Rigidbody;

using Eigen::AngleAxisf;
using Eigen::Quaternionf;
using Eigen::Vector3f;
using adcs::Magnetorquer;
using adcs::ReactionWheel;
using adcs::Rigidbody;


export namespace adcs {

class Spacecraft : public Rigidbody {

    Vector3f mEarthFieldCraft;
    ReactionWheel mRWheelX;
    ReactionWheel mRWheelY;
    ReactionWheel mRWheelZ;
    Magnetorquer mMagtorqueX;
    Magnetorquer mMagtorqueY;
    Magnetorquer mMagtorqueZ;

public:

    const auto& earthFieldCraft () const { return mEarthFieldCraft; }
    const auto& rWheelX ()         const { return mRWheelX;    }
    auto&       rWheelX ()               { return mRWheelX;    }
    const auto& rWheelY ()         const { return mRWheelY;    }
    auto&       rWheelY ()               { return mRWheelY;    }
    const auto& rWheelZ ()         const { return mRWheelZ;    }
    auto&       rWheelZ ()               { return mRWheelZ;    }
    const auto& magtorqueX ()      const { return mMagtorqueX; }
    auto&       magtorqueX ()            { return mMagtorqueX; }
    const auto& magtorqueY ()      const { return mMagtorqueY; }
    auto&       magtorqueY ()            { return mMagtorqueY; }
    const auto& magtorqueZ ()      const { return mMagtorqueZ; }
    auto&       magtorqueZ ()            { return mMagtorqueZ; }

    void setEarthFieldCraft (const Vector3f& earthFieldCraft) { mEarthFieldCraft = earthFieldCraft; }

    Spacecraft() {}

    void step (const float deltaTime) {

        if (deltaTime == 0.0f) return;

        // Step rwheels, track delta momentum for exchanging with craft
        const Vector3f rwheelPreStepAngularMomentum (
            mRWheelX.rigidbody().angularMomentum().x(),
            mRWheelY.rigidbody().angularMomentum().y(),
            mRWheelZ.rigidbody().angularMomentum().z()
        );

        mRWheelX.step(deltaTime);
        mRWheelY.step(deltaTime);
        mRWheelZ.step(deltaTime);

        const Vector3f rwheelPostStepAngularMomentum (
            mRWheelX.rigidbody().angularMomentum().x(),
            mRWheelY.rigidbody().angularMomentum().y(),
            mRWheelZ.rigidbody().angularMomentum().z()
        );

        const Vector3f rwheelDeltaAngularMomentum = rwheelPostStepAngularMomentum - rwheelPreStepAngularMomentum;

        // Step magtorques, track impulse for updating craft momentum
        const Vector3f magtorqueImpulse = Vector3f(
            mMagtorqueX.step(deltaTime),
            mMagtorqueY.step(deltaTime),
            mMagtorqueZ.step(deltaTime)
        ).cross(mEarthFieldCraft);

        setAngularMomentum(angularMomentum() + -rwheelDeltaAngularMomentum + magtorqueImpulse);
        Rigidbody::step(deltaTime, rwheelPostStepAngularMomentum);
    }
};

} // export namespace adcs
