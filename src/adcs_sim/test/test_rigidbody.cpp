#include <Eigen/Dense>
#include <gtest/gtest.h>
#include <sstream>
#include <string>

import adcs.Rigidbody;

using adcs::Rigidbody;
using Eigen::AngleAxisf;
using Eigen::Quaternionf;
using Eigen::Vector3f;

struct ConfiguredRigidbody : testing::Test {

    const Vector3f inertiaKgM2 = Vector3f(1.0f, 2.0f, 4.0f);

    Rigidbody body;

    void SetUp () override { body.setRotationalInertia(inertiaKgM2); }
};

TEST (Rigidbody, Defaults) {

    // unit cube: I = (s_y^2 + s_z^2, s_x^2 + s_z^2, s_x^2 + s_y^2)
    const Vector3f expectedInertiaKgM2 = Vector3f(2.0f, 2.0f, 2.0f);

    const Rigidbody body;

    EXPECT_EQ(body.angularVelocity(), Vector3f::Zero());
    EXPECT_EQ(body.torque(), Vector3f::Zero());
    EXPECT_EQ(body.rotationalInertia(), expectedInertiaKgM2);
}

TEST_F (ConfiguredRigidbody, Setters) {

    const Vector3f angularVelocityRadS = Vector3f(1.0f, 2.0f, 3.0f);
    const Vector3f torqueNm            = Vector3f(4.0f, 5.0f, 6.0f);

    body.setAngularVelocity(angularVelocityRadS);
    body.setTorque(torqueNm);

    EXPECT_EQ(body.rotationalInertia(), inertiaKgM2);
    EXPECT_EQ(body.angularVelocity(), angularVelocityRadS);
    EXPECT_EQ(body.torque(), torqueNm);
}

TEST_F (ConfiguredRigidbody, AngularMomentumFromAngularVelocity) {

    const Vector3f angularVelocityRadS        = Vector3f(1.0f, 2.0f, 3.0f);
    const Vector3f expectedAngularMomentumNmS = angularVelocityRadS.cwiseProduct(inertiaKgM2);

    body.setAngularVelocity(angularVelocityRadS);
    EXPECT_EQ(body.angularMomentum(), expectedAngularMomentumNmS);
}

TEST_F (ConfiguredRigidbody, AngularVelocityFromAngularMomentum) {

    const Vector3f angularMomentumNmS          = Vector3f(1.0f, 4.0f, 12.0f);
    const Vector3f expectedAngularVelocityRadS = angularMomentumNmS.cwiseQuotient(inertiaKgM2);

    body.setAngularMomentum(angularMomentumNmS);
    EXPECT_EQ(body.angularVelocity(), expectedAngularVelocityRadS);
}

TEST_F (ConfiguredRigidbody, DeltaTimeZeroPreservesState) {

    const Vector3f angularVelocityRadS = Vector3f(1.0f, 2.0f, 3.0f);
    const Vector3f torqueNm            = Vector3f(4.0f, 5.0f, 6.0f);
    const float    deltaTimeS          = 0.0f;

    body.setAngularVelocity(angularVelocityRadS);
    body.setTorque(torqueNm);

    body.step(deltaTimeS);
    const Quaternionf rotation = body.rotation();

    EXPECT_EQ(body.angularVelocity(), angularVelocityRadS);
    EXPECT_EQ(body.torque(), torqueNm);
    EXPECT_TRUE(rotation.isApprox(Quaternionf::Identity()));
}

TEST_F (ConfiguredRigidbody, TorqueAcceleratesAndIsConsumed) {

    const Vector3f torqueNm   = Vector3f(1.0f, 0.0f, 0.0f);
    const float    deltaTimeS = 0.1f;

    body.setTorque(torqueNm);

    body.step(deltaTimeS);
    const Vector3f expectedAngularVelocityRadS = torqueNm.cwiseQuotient(inertiaKgM2) * deltaTimeS;

    EXPECT_TRUE(body.angularVelocity().isApprox(expectedAngularVelocityRadS));
    EXPECT_EQ(body.torque(), Vector3f::Zero());
}

TEST_F (ConfiguredRigidbody, PrincipalAxisSpinIsSteady) {

    const Vector3f angularVelocityRadS = Vector3f(0.0f, 0.0f, 1.0f);
    const float    deltaTimeS          = 0.01f;
    const int      stepCount           = 100;

    body.setAngularVelocity(angularVelocityRadS);
    for (int i = 0; i < stepCount; ++i) body.step(deltaTimeS);

    EXPECT_TRUE(body.angularVelocity().isApprox(angularVelocityRadS));
}

TEST_F (ConfiguredRigidbody, SpinRotatesOrientation) {

    const Vector3f angularVelocityRadS = Vector3f(0.0f, 0.0f, 1.0f);
    const float    deltaTimeS          = 0.01f;
    const int      stepCount           = 100;

    body.setAngularVelocity(angularVelocityRadS);
    for (int i = 0; i < stepCount; ++i) body.step(deltaTimeS);

    const Quaternionf rotation      = body.rotation();
    const float       totalAngleRad = angularVelocityRadS.norm() * deltaTimeS * static_cast<float>(stepCount);
    const Quaternionf expectedRotation(AngleAxisf(totalAngleRad, Vector3f::UnitZ()));

    const float tolerance = 1e-4f;
    EXPECT_TRUE(rotation.isApprox(expectedRotation, tolerance));
    EXPECT_NEAR(rotation.norm(), 1.0f, tolerance);
}

TEST_F (ConfiguredRigidbody, AngularMomentumIsConservedWithoutTorque) {

    const Vector3f angularVelocityRadS = Vector3f(1.0f, 0.5f, 0.25f);
    const float    deltaTimeS          = 0.001f;
    const int      stepCount           = 1000;

    body.setAngularVelocity(angularVelocityRadS);

    const float initialMomentumNmS = body.angularMomentum().norm();
    for (int i = 0; i < stepCount; ++i) body.step(deltaTimeS);
    const float momentumNmS = body.angularMomentum().norm();

    const float tolerance = 1e-3f;
    EXPECT_NEAR(momentumNmS, initialMomentumNmS, tolerance);
}

TEST_F (ConfiguredRigidbody, InternalMomentumCouplesIntoDynamics) {

    const Vector3f angularVelocityRadS = Vector3f(1.0f, 0.0f, 0.0f);
    const Vector3f internalMomentumNmS = Vector3f(0.0f, 1.0f, 0.0f);
    const float    deltaTimeS          = 0.01f;

    body.setAngularVelocity(angularVelocityRadS);
    body.step(deltaTimeS, internalMomentumNmS);

    const float angularVelocityZRadS = body.angularVelocity().z();
    EXPECT_LT(angularVelocityZRadS, 0.0f);
}

TEST_F (ConfiguredRigidbody, StreamOutput) {

    std::ostringstream out;
    out << body;
    const std::string output = out.str();

    EXPECT_NE(output.find("Angular Velocity:"), std::string::npos);
    EXPECT_NE(output.find("Torque:"), std::string::npos);
    EXPECT_NE(output.find("Rotational Inertia:"), std::string::npos);
}
