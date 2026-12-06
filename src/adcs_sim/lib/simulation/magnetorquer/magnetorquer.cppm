module;
#include <algorithm>
#include <cmath>
#include <iostream>
export module adcs.Magnetorquer;


export namespace adcs {

class Magnetorquer {

    // Properties
    float mMaxVoltage = 0.0f;
    float mResistance = 0.0f;
    float mInductance = 0.0f;
    float mDipolePerAmp = 0.0f;

    // State
    float mVoltage = 0.0f;
    float mCurrent = 0.0f;

public:

    auto maxVoltage          () const { return mMaxVoltage;          }
    auto resistance          () const { return mResistance;          }
    auto inductance          () const { return mInductance;          }
    auto dipolePerAmp        () const { return mDipolePerAmp;        }
    auto voltage             () const { return mVoltage;             }
    auto current             () const { return mCurrent;             }

    void setMaxVoltage          (const auto maxVoltage)          { mMaxVoltage = maxVoltage;                   }
    void setResistance          (const auto resistance)          { mResistance = resistance;                   }
    void setInductance          (const auto inductance)          { mInductance = inductance;                   }
    void setDipolePerAmp        (const auto dipolePerAmp)        { mDipolePerAmp = dipolePerAmp;               }

    void setDipole (const auto dipole) {
        const float voltage = dipole / mDipolePerAmp * mResistance;
        mVoltage = std::clamp(voltage, -mMaxVoltage, mMaxVoltage);
    }

    float step (const float deltaTime) {

        if (deltaTime == 0.0f) return 0.0f;
        
        const auto targetCurrent = mVoltage / mResistance;
        const auto timeConstant = mInductance / mResistance;

        const auto startCurrent = mCurrent;
        const auto currentError = targetCurrent - startCurrent;
        const auto deltaCurrent = currentError * -std::expm1(-deltaTime / timeConstant);
        const auto endCurrent = startCurrent + deltaCurrent;

        const float charge =  targetCurrent * deltaTime - deltaCurrent * timeConstant;

        mCurrent = endCurrent;
        return charge * mDipolePerAmp;
    }

    friend std::ostream& operator<< (std::ostream& ostream, const Magnetorquer& instance) {
        return ostream
            << "Max Voltage: " << instance.mMaxVoltage << "\n"
            << "Resistance: " << instance.mResistance << "\n"
            << "Inductance: " << instance.mInductance << "\n"
            << "Dipole per Amp: " << instance.mDipolePerAmp << "\n"
            << "Voltage: " << instance.mVoltage << "\n"
            << "Current: " << instance.mCurrent;
    }
};

} // export namespace adcs
