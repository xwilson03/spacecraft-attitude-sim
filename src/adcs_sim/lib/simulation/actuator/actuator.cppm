module;
#include <algorithm>
#include <cmath>
#include <iostream>
export module adcs.Actuator;


export namespace adcs {

class Actuator {

    // Properties
    float mMaxVoltage = 0.0f;
    float mMaxCurrent = 0.0f;
    float mResistance = 0.0f;
    float mMotorConstant = 0.0f; // Nm/Amp

    // State
    float mVoltage = 0.0f;

    float computeImpulse (
            const float startSpeed,
            const float inertia,
            const float deltaTime,
            const float timeConstant
    ) const {

        const auto targetSpeed = mVoltage / mMotorConstant;
        const auto maxTorque = mMotorConstant * mMaxCurrent;
        const auto maxAcceleration = maxTorque / inertia;

        const auto error = targetSpeed - startSpeed;
        const auto acceleration = std::clamp(
            error * -std::expm1(-deltaTime / timeConstant),
            -maxAcceleration * deltaTime,
            maxAcceleration * deltaTime
        );

        return acceleration * inertia;
    }

public:

    auto maxVoltage    () const { return mMaxVoltage;    }
    auto maxCurrent    () const { return mMaxCurrent;    }
    auto resistance    () const { return mResistance;    }
    auto motorConstant () const { return mMotorConstant; }
    auto voltage       () const { return mVoltage;       }

    void setMaxVoltage    (const auto maxVoltage)    { mMaxVoltage = maxVoltage;       }
    void setMaxCurrent    (const auto maxCurrent)    { mMaxCurrent = maxCurrent;       }
    void setResistance    (const auto resistance)    { mResistance = resistance;       }
    void setMotorConstant (const auto motorConstant) { mMotorConstant = motorConstant; }

    void setVoltage (const auto voltage) {
        mVoltage = std::clamp(voltage, -mMaxVoltage, mMaxVoltage);
    }

    float step (
        const float deltaTime,
        const float startSpeed,
        const float inertia
    ) {
        if (deltaTime == 0.0f) return 0.0f;

        const float timeConstant = (mResistance * inertia) / (mMotorConstant * mMotorConstant);
        return computeImpulse(startSpeed, inertia, deltaTime, timeConstant);
    }

    friend std::ostream& operator<< (std::ostream& ostream, const Actuator& instance) {
        return ostream
            << "Max Voltage: " << instance.mMaxVoltage << "\n"
            << "Max Current: " << instance.mMaxCurrent << "\n"
            << "Resistance: " << instance.mResistance << "\n"
            << "Motor Constant: " << instance.mMotorConstant << "\n"
            << "Voltage: " << instance.mVoltage;
    }
};

} // export namespace adcs
