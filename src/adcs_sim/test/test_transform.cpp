#include <Eigen/Dense>
#include <gtest/gtest.h>
#include <numbers>
#include <sstream>
#include <string>

import adcs.Transform;

using adcs::Transform;
using Eigen::AngleAxisf;
using Eigen::Matrix4f;
using Eigen::Quaternionf;
using Eigen::Vector3f;

struct TransformTest : testing::Test {

    const Vector3f positionM = Vector3f(1.0f, 2.0f, 3.0f);
    const Vector3f scale     = Vector3f(4.0f, 5.0f, 6.0f);
    const float    angleRad  = 0.5f;

    Transform transform;
};

TEST_F (TransformTest, Defaults) {

    const Quaternionf rotation = transform.rotation();
    const Matrix4f    matrix   = transform.affine().matrix();

    EXPECT_EQ(transform.position(), Vector3f::Zero());
    EXPECT_TRUE(rotation.isApprox(Quaternionf::Identity()));
    EXPECT_EQ(transform.scale(), Vector3f::Ones());
    EXPECT_TRUE(matrix.isApprox(Matrix4f::Identity()));
}

TEST_F (TransformTest, Setters) {

    transform.setPosition(positionM);
    transform.setScale(scale);
    EXPECT_EQ(transform.position(), positionM);
    EXPECT_EQ(transform.scale(), scale);
}

TEST_F (TransformTest, SetRotationFromQuaternion) {

    const Quaternionf rotation(AngleAxisf(angleRad, Vector3f::UnitX()));

    transform.setRotation(rotation);
    const Quaternionf resultRotation = transform.rotation();
    EXPECT_TRUE(resultRotation.isApprox(rotation));
}

TEST_F (TransformTest, SetRotationFromEulerXAxis) {

    const Quaternionf expectedRotation(AngleAxisf(angleRad, Vector3f::UnitX()));

    transform.setRotation(Vector3f(angleRad, 0.0f, 0.0f));
    const Quaternionf resultRotation = transform.rotation();
    EXPECT_TRUE(resultRotation.isApprox(expectedRotation));
}

TEST_F (TransformTest, SetRotationFromEulerYAxis) {

    const Quaternionf expectedRotation(AngleAxisf(angleRad, Vector3f::UnitY()));

    transform.setRotation(Vector3f(0.0f, angleRad, 0.0f));
    const Quaternionf resultRotation = transform.rotation();
    EXPECT_TRUE(resultRotation.isApprox(expectedRotation));
}

TEST_F (TransformTest, SetRotationFromEulerZAxis) {

    const Quaternionf expectedRotation(AngleAxisf(angleRad, Vector3f::UnitZ()));

    transform.setRotation(Vector3f(0.0f, 0.0f, angleRad));
    const Quaternionf resultRotation = transform.rotation();
    EXPECT_TRUE(resultRotation.isApprox(expectedRotation));
}

TEST_F (TransformTest, EulerRotationOrderIsYXZ) {

    const float xRad = 0.1f;
    const float yRad = 0.2f;
    const float zRad = 0.3f;

    transform.setRotation(Vector3f(xRad, yRad, zRad));
    const Quaternionf resultRotation = transform.rotation();

    const Quaternionf expectedRotation = Quaternionf(AngleAxisf(yRad, Vector3f::UnitY())) *
                                         Quaternionf(AngleAxisf(xRad, Vector3f::UnitX())) *
                                         Quaternionf(AngleAxisf(zRad, Vector3f::UnitZ()));
    EXPECT_TRUE(resultRotation.isApprox(expectedRotation));
}

TEST_F (TransformTest, AffineAppliesScaleThenRotationThenPosition) {

    const float       quarterTurnRad = std::numbers::pi_v<float> / 2.0f;
    const Vector3f    pointM         = Vector3f::UnitX();
    const Quaternionf rotation(AngleAxisf(quarterTurnRad, Vector3f::UnitZ()));

    transform.setPosition(positionM);
    transform.setScale(scale);
    transform.setRotation(rotation);
    const Vector3f transformedPointM = transform.affine() * pointM;

    const Vector3f expectedPointM = positionM + rotation * scale.cwiseProduct(pointM);
    EXPECT_TRUE(transformedPointM.isApprox(expectedPointM));
}

TEST_F (TransformTest, StreamOutput) {

    std::ostringstream out;
    out << transform;

    const std::string expected = "Position: 0\n0\n0\nRotation: 0\n0\n0\n1\nScale: 1\n1\n1\n";
    EXPECT_EQ(out.str(), expected);
}
