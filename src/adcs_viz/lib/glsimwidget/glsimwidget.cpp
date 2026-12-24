#include "glsimwidget.hpp"

#include <Eigen/Dense>
#include <GL/gl.h>
#include <QOpenGLBuffer>
#include <QOpenGLContext>
#include <QOpenGLVertexArrayObject>
#include <algorithm>
#include <assimp/Importer.hpp>
#include <assimp/color4.h>
#include <assimp/material.h>
#include <assimp/mesh.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <assimp/vector3.h>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <iostream>
#include <limits>
#include <mutex>
#include <qopenglext.h>
#include <qopenglshaderprogram.h>
#include <qvectornd.h>
#include <random>
#include <source_location>
#include <span>
#include <vector>

// NOLINTBEGIN(misc-include-cleaner)
using Eigen::Affine3f;
using Eigen::Matrix4f;
using Eigen::Vector3f;
// NOLINTEND(misc-include-cleaner)

namespace {

constexpr float    kAtmoScale        = 1.05f;
constexpr int      kWindowWidth      = 800;
constexpr int      kWindowHeight     = 600;
constexpr size_t   kVerticesPerQuad  = 6;
constexpr unsigned kSphereResolution = 128;
constexpr size_t   kStarCount        = 3000;
constexpr unsigned kStarSeed         = 0;
const Vector3f     kSunDir           = Vector3f(0.560f, 0.347f, -0.752f).normalized();

} // namespace

namespace adcs {

TexVertex GLSimWidget::createSphereVertex (const float phi, const float theta) const {
    const float x = std::sin(theta) * std::cos(phi);
    const float y = std::cos(theta);
    const float z = std::sin(theta) * std::sin(phi);
    // clang-format off
    return {
        x, y, z,
        x, y, z,
        phi / (2 * pi),
        theta / pi
    };
    // clang-format on
}

std::vector<TexVertex> GLSimWidget::createSphereVertices (const unsigned resolution) {
    const float deltaPhi   = 2 * pi / static_cast<float>(resolution);
    const float deltaTheta = pi / static_cast<float>(resolution);

    std::vector<TexVertex> vertices;
    vertices.reserve(static_cast<size_t>(resolution) * resolution * kVerticesPerQuad);
    for (unsigned x = 0; x < resolution; x++) {
        for (unsigned y = 0; y < resolution; y++) {

            const float phi1   = deltaPhi * static_cast<float>(x);
            const float phi2   = deltaPhi * static_cast<float>(x + 1);
            const float theta1 = deltaTheta * static_cast<float>(y);
            const float theta2 = deltaTheta * static_cast<float>(y + 1);

            const auto a = createSphereVertex(phi1, theta1);
            const auto b = createSphereVertex(phi1, theta2);
            const auto c = createSphereVertex(phi2, theta2);
            const auto d = createSphereVertex(phi2, theta1);

            vertices.insert(vertices.end(), { a, c, b, a, d, c });
        }
    }

    return vertices;
}

SimpleVertex GLSimWidget::createSimpleSphereVertex (const float phi, const float theta) {
    const float x = std::sin(theta) * std::cos(phi);
    const float y = std::cos(theta);
    const float z = std::sin(theta) * std::sin(phi);
    return { x, y, z };
}

std::vector<SimpleVertex> GLSimWidget::createSimpleSphereVertices (const unsigned resolution) const {
    const float deltaPhi   = 2 * pi / static_cast<float>(resolution);
    const float deltaTheta = pi / static_cast<float>(resolution);

    std::vector<SimpleVertex> vertices;
    vertices.reserve(static_cast<size_t>(resolution) * resolution * kVerticesPerQuad);
    for (unsigned x = 0; x < resolution; x++) {
        for (unsigned y = 0; y < resolution; y++) {

            const float phi1   = deltaPhi * static_cast<float>(x);
            const float phi2   = deltaPhi * static_cast<float>(x + 1);
            const float theta1 = deltaTheta * static_cast<float>(y);
            const float theta2 = deltaTheta * static_cast<float>(y + 1);

            const auto a = createSimpleSphereVertex(phi1, theta1);
            const auto b = createSimpleSphereVertex(phi1, theta2);
            const auto c = createSimpleSphereVertex(phi2, theta2);
            const auto d = createSimpleSphereVertex(phi2, theta1);

            vertices.insert(vertices.end(), { a, c, b, a, d, c });
        }
    }

    return vertices;
}

std::vector<Star> GLSimWidget::createStars (const size_t count) const {
    std::mt19937                          generator(kStarSeed);
    std::uniform_real_distribution<float> distribution(0.0f, 1.0f);

    std::vector<Star> stars;
    stars.reserve(count);
    for (size_t i = 0; i < count; i++) {

        const float phi = 2 * pi * distribution(generator);
        const float y   = 2 * distribution(generator) - 1;
        const float r   = std::sqrt(1 - y * y);

        const float x = r * std::cos(phi);
        const float z = r * std::sin(phi);

        const float size = std::pow(distribution(generator), 4.0f) * 12.5f;
        const float tint = std::pow(distribution(generator), 4.0f);

        stars.push_back({ x, y, z, size, tint });
    }
    return stars;
}

void GLSimWidget::initializeGL () {

    // Initialize function ptrs, set clear color, depth bit
    initializeOpenGLFunctions();
    glClearColor(0.0, 0.0, 0.0, 1.0);

    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);

    // Initialize craft object
    {
        mCraftVAO.create();
        QOpenGLVertexArrayObject::Binder vaoBinder(&mCraftVAO);

        mCraftVBO.create();
        mCraftVBO.bind();
        mCraftVBO.allocate(mCraftVertices.data(), static_cast<int>(mCraftVertices.size() * sizeof(Vertex)));

        // Compile shaders
        if (!mCraftProgram.addShaderFromSourceFile(QOpenGLShader::Vertex, mCraftVertPath.string().c_str())) {
            const std::string log = mCraftProgram.log().toStdString();
            std::cerr << "Craft vertex shader compilation failed. What: " << log << '\n';
        }
        if (!mCraftProgram.addShaderFromSourceFile(QOpenGLShader::Fragment, mCraftFragPath.string().c_str())) {
            const std::string log = mCraftProgram.log().toStdString();
            std::cerr << "Craft fragment shader compilation failed. What: " << log << '\n';
        }
        if (!mCraftProgram.link()) {
            const std::string log = mCraftProgram.log().toStdString();
            std::cerr << "Craft shader program linking failed. What: " << log << '\n';
        }

        mCraftProgram.enableAttributeArray(0);
        mCraftProgram.enableAttributeArray(1);
        mCraftProgram.enableAttributeArray(2);
        mCraftProgram.setAttributeBuffer(0, GL_FLOAT, offsetof(Vertex, x), 3, sizeof(Vertex));
        mCraftProgram.setAttributeBuffer(1, GL_FLOAT, offsetof(Vertex, nx), 3, sizeof(Vertex));
        mCraftProgram.setAttributeBuffer(2, GL_FLOAT, offsetof(Vertex, r), 3, sizeof(Vertex));
    }

    // Initialize planet object
    {
        mPlanetVAO.create();
        QOpenGLVertexArrayObject::Binder vaoBinder(&mPlanetVAO);

        mPlanetVBO.create();
        mPlanetVBO.bind();
        mPlanetVBO.allocate(mPlanetVertices.data(), static_cast<int>(mPlanetVertices.size() * sizeof(TexVertex)));

        // Compile shaders
        if (!mPlanetProgram.addShaderFromSourceFile(QOpenGLShader::Vertex, mPlanetVertPath.string().c_str())) {
            const std::string log = mPlanetProgram.log().toStdString();
            std::cerr << "Planet vertex shader compilation failed. What: " << log << '\n';
        }
        if (!mPlanetProgram.addShaderFromSourceFile(QOpenGLShader::Fragment, mPlanetFragPath.string().c_str())) {
            const std::string log = mPlanetProgram.log().toStdString();
            std::cerr << "Planet fragment shader compilation failed. What: " << log << '\n';
        }
        if (!mPlanetProgram.link()) {
            const std::string log = mPlanetProgram.log().toStdString();
            std::cerr << "Planet shader program linking failed. What: " << log << '\n';
        }

        mPlanetProgram.enableAttributeArray(0);
        mPlanetProgram.enableAttributeArray(1);
        mPlanetProgram.enableAttributeArray(2);
        mPlanetProgram.setAttributeBuffer(0, GL_FLOAT, offsetof(TexVertex, x), 3, sizeof(TexVertex));
        mPlanetProgram.setAttributeBuffer(1, GL_FLOAT, offsetof(TexVertex, nx), 3, sizeof(TexVertex));
        mPlanetProgram.setAttributeBuffer(2, GL_FLOAT, offsetof(TexVertex, u), 2, sizeof(TexVertex));

        mPlanetTex.setData(mPlanetImage, QOpenGLTexture::GenerateMipMaps);
        mPlanetTex.setMinificationFilter(QOpenGLTexture::LinearMipMapLinear);
        mPlanetTex.setMagnificationFilter(QOpenGLTexture::Linear);
        mPlanetTex.setWrapMode(QOpenGLTexture::DirectionS, QOpenGLTexture::Repeat);
        mPlanetTex.setWrapMode(QOpenGLTexture::DirectionT, QOpenGLTexture::ClampToEdge);
    }

    // Initialize atmosphere object
    {
        mAtmoVAO.create();
        QOpenGLVertexArrayObject::Binder vaoBinder(&mAtmoVAO);

        mAtmoVBO.create();
        mAtmoVBO.bind();
        mAtmoVBO.allocate(mAtmoVertices.data(), static_cast<int>(mAtmoVertices.size() * sizeof(SimpleVertex)));

        // Compile shaders
        if (!mAtmoProgram.addShaderFromSourceFile(QOpenGLShader::Vertex, mAtmoVertPath.string().c_str())) {
            const std::string log = mAtmoProgram.log().toStdString();
            std::cerr << "Atmosphere vertex shader compilation failed. What: " << log << '\n';
        }
        if (!mAtmoProgram.addShaderFromSourceFile(QOpenGLShader::Fragment, mAtmoFragPath.string().c_str())) {
            const std::string log = mAtmoProgram.log().toStdString();
            std::cerr << "Atmosphere fragment shader compilation failed. What: " << log << '\n';
        }
        if (!mAtmoProgram.link()) {
            const std::string log = mAtmoProgram.log().toStdString();
            std::cerr << "Atmosphere shader program linking failed. What: " << log << '\n';
        }

        mAtmoProgram.enableAttributeArray(0);
        mAtmoProgram.setAttributeBuffer(0, GL_FLOAT, offsetof(SimpleVertex, x), 3, sizeof(SimpleVertex));
    }

    // Initialize stars
    {
        mStarsVAO.create();
        QOpenGLVertexArrayObject::Binder vaoBinder(&mStarsVAO);

        mStarsVBO.create();
        mStarsVBO.bind();
        mStarsVBO.allocate(mStars.data(), static_cast<int>(mStars.size() * sizeof(Star)));

        // Compile shaders
        if (!mStarsProgram.addShaderFromSourceFile(QOpenGLShader::Vertex, mStarsVertPath.string().c_str())) {
            const std::string log = mStarsProgram.log().toStdString();
            std::cerr << "Stars vertex shader compilation failed. What: " << log << '\n';
        }
        if (!mStarsProgram.addShaderFromSourceFile(QOpenGLShader::Fragment, mStarsFragPath.string().c_str())) {
            const std::string log = mStarsProgram.log().toStdString();
            std::cerr << "Stars fragment shader compilation failed. What: " << log << '\n';
        }
        if (!mStarsProgram.link()) {
            const std::string log = mStarsProgram.log().toStdString();
            std::cerr << "Stars shader program linking failed. What: " << log << '\n';
        }

        mStarsProgram.enableAttributeArray(0);
        mStarsProgram.enableAttributeArray(1);
        mStarsProgram.enableAttributeArray(2);
        mStarsProgram.setAttributeBuffer(0, GL_FLOAT, offsetof(Star, x), 3, sizeof(Star));
        mStarsProgram.setAttributeBuffer(1, GL_FLOAT, offsetof(Star, size), 1, sizeof(Star));
        mStarsProgram.setAttributeBuffer(2, GL_FLOAT, offsetof(Star, tint), 1, sizeof(Star));
    }
}

void GLSimWidget::paintGL () {

    Pose spacecraftPose;
    Pose planetPose;
    Pose cameraPose;

    {
        std::scoped_lock lock(mScene.mutex);
        spacecraftPose = mScene.spacecraft;
        planetPose     = mScene.planet;
        cameraPose     = mScene.camera;
    }

    // Center visual around spacecraft
    planetPose.position -= spacecraftPose.position;
    spacecraftPose.position.setZero();

    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // Recalculate mvp in case aspect ratio or model transform changed
    const auto aspectRatio  = static_cast<float>(width()) / static_cast<float>(height());
    mProjectionMatrix(0, 0) = mFocalDistance / aspectRatio;

    Matrix4f craftModelMatrix          = Matrix4f::Identity();
    craftModelMatrix.block<3, 3>(0, 0) = spacecraftPose.rotation.toRotationMatrix();
    craftModelMatrix.block<3, 1>(0, 3) = spacecraftPose.position;

    Matrix4f planetModelMatrix          = Matrix4f::Identity();
    planetModelMatrix.block<3, 3>(0, 0) = planetPose.rotation.toRotationMatrix() * planetPose.scale.asDiagonal();
    planetModelMatrix.block<3, 1>(0, 3) = planetPose.position;

    Matrix4f viewMatrix = Matrix4f::Identity();
    // NOLINTNEXTLINE(misc-include-cleaner)
    const Eigen::Matrix3f cameraRotInv = cameraPose.rotation.inverse().toRotationMatrix();
    viewMatrix.block<3, 3>(0, 0)       = cameraRotInv;
    viewMatrix.block<3, 1>(0, 3)       = -cameraRotInv * cameraPose.position;

    Matrix4f starsModelMatrix = Matrix4f::Identity();
    starsModelMatrix.block<3, 3>(0, 0) *= kCameraFarPlane / 2;
    starsModelMatrix.block<3, 1>(0, 3) = cameraPose.position;

    Matrix4f atmoScaleMatrix = Matrix4f::Identity();
    atmoScaleMatrix.block<3, 3>(0, 0) *= kAtmoScale; // dont scale w component! otherwise it re-normalizes
    const Matrix4f atmoModelMatrix = planetModelMatrix * atmoScaleMatrix;

    QMatrix4x4 planetModelQ;
    QMatrix4x4 craftModelQ;

    // NOLINTBEGIN(misc-include-cleaner)
    Eigen::Map<Eigen::Matrix4f>(mCraftMVPMatrix.data())  = mProjectionMatrix * viewMatrix * craftModelMatrix;
    Eigen::Map<Eigen::Matrix4f>(mPlanetMVPMatrix.data()) = mProjectionMatrix * viewMatrix * planetModelMatrix;
    Eigen::Map<Eigen::Matrix4f>(mStarsMVPMatrix.data())  = mProjectionMatrix * viewMatrix * starsModelMatrix;
    Eigen::Map<Eigen::Matrix4f>(mAtmoMVPMatrix.data())   = mProjectionMatrix * viewMatrix * atmoModelMatrix;
    Eigen::Map<Eigen::Matrix4f>(craftModelQ.data())      = craftModelMatrix;
    Eigen::Map<Eigen::Matrix4f>(planetModelQ.data())     = planetModelMatrix;
    // NOLINTEND(misc-include-cleaner)

    const Vector3f  cameraPosAtmo = Affine3f(atmoModelMatrix).inverse() * cameraPose.position;
    const QVector3D cameraPosAtmoQ(cameraPosAtmo.x(), cameraPosAtmo.y(), cameraPosAtmo.z());

    const QVector3D sunDirQ(kSunDir.x(), kSunDir.y(), kSunDir.z());

    // Dim craft as it passes into planet's' shadow
    const Vector3f craftFromPlanet = -planetPose.position;
    const float    craftAlongSun   = craftFromPlanet.dot(kSunDir);
    const float    craftOffAxis    = (craftFromPlanet - craftAlongSun * kSunDir).norm();
    const float    craftShadowEdge = (craftOffAxis / planetPose.scale.x() - 1.0f) / (kAtmoScale - 1.0f);
    const float    craftSunlit     = (craftAlongSun < 0.0f) ? std::clamp(craftShadowEdge, 0.0f, 1.0f) : 1.0f;

    // Draw Stars
    {
        // Set shader program
        mStarsProgram.bind();
        mStarsProgram.setUniformValue("aMVP", mStarsMVPMatrix);

        // Bind and render mesh
        glDepthMask(GL_FALSE);
        QOpenGLVertexArrayObject::Binder vaoBinder(&mStarsVAO);
        glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(mStars.size()));
        glDepthMask(GL_TRUE);

        mStarsProgram.release();
    }

    // Draw Planet
    {
        // Set shader program and update MVP matrix
        mPlanetProgram.bind();
        mPlanetProgram.setUniformValue("aMVP", mPlanetMVPMatrix);
        mPlanetProgram.setUniformValue("aModel", planetModelQ);
        mPlanetProgram.setUniformValue("aSunDir", sunDirQ);

        // Bind texture
        mPlanetTex.bind();

        // Bind and render mesh
        glDepthMask(GL_FALSE);
        QOpenGLVertexArrayObject::Binder vaoBinder(&mPlanetVAO);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(mPlanetVertices.size()));
        glDepthMask(GL_TRUE);

        mPlanetTex.release();
        mPlanetProgram.release();
    }

    // Draw Atmosphere
    {
        // Set shader program
        mAtmoProgram.bind();
        mAtmoProgram.setUniformValue("aMVP", mAtmoMVPMatrix);
        mAtmoProgram.setUniformValue("aCameraPosAtmo", cameraPosAtmoQ);
        mAtmoProgram.setUniformValue("aModel", planetModelQ);
        mAtmoProgram.setUniformValue("aSunDir", sunDirQ);

        // Bind and render mesh
        glEnable(GL_BLEND);
        glDepthMask(GL_FALSE);
        QOpenGLVertexArrayObject::Binder vaoBinder(&mAtmoVAO);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(mAtmoVertices.size()));
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);

        mAtmoProgram.release();
    }

    // Draw Spacecraft
    {
        // Set shader program and update MVP matrix
        mCraftProgram.bind();
        mCraftProgram.setUniformValue("aMVP", mCraftMVPMatrix);

        mCraftProgram.setUniformValue("aModel", craftModelQ);
        mCraftProgram.setUniformValue("aSunDir", sunDirQ);
        mCraftProgram.setUniformValue("aSunlit", craftSunlit);

        // Bind and render mesh without culling
        QOpenGLVertexArrayObject::Binder vaoBinder(&mCraftVAO);

        glDisable(GL_CULL_FACE);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(mCraftVertices.size()));
        glEnable(GL_CULL_FACE);

        mCraftProgram.release();
    }
}

GLSimWidget::GLSimWidget (Scene& aScene)
: mScene(aScene) {
    resize(kWindowWidth, kWindowHeight);
    setWindowTitle("Spacecraft Attitude Sim");

    // Projection Matrix
    float aspectRatio = static_cast<float>(width()) / static_cast<float>(height());

    // clang-format off
    mProjectionMatrix(0, 0) = mFocalDistance / aspectRatio;                                                     // scale X to +-1 in screen-space
    mProjectionMatrix(1, 1) = mFocalDistance;                                                                   // scale Y to +-1 in screen-space
    mProjectionMatrix(2, 2) = (kCameraNearPlane + kCameraFarPlane) / -(kCameraFarPlane - kCameraNearPlane);     // depth = (Az + B) / (-z); scale
    mProjectionMatrix(2, 3) = 2 * kCameraFarPlane * (kCameraNearPlane / -(kCameraFarPlane - kCameraNearPlane)); // near plane to -1 and far to +1
    mProjectionMatrix(3, 2) = -1.0f;                                                                            // divide all by -z for perspective scaling
    // clang-format on

    // Import Asset Data

    const std::filesystem::path dataDir { APP_RESOURCE_DIR };
    const auto                  assetsDir = dataDir / "assets";

    const auto craftMeshPath = assetsDir / "Galileo.glb";
    mCraftVertPath           = assetsDir / "galileo.vert";
    mCraftFragPath           = assetsDir / "galileo.frag";

    const auto planetImagePath = assetsDir / "HD_189733_b.jpg";
    mPlanetVertPath            = assetsDir / "HD_189733_b.vert";
    mPlanetFragPath            = assetsDir / "HD_189733_b.frag";

    mAtmoVertPath = assetsDir / "atmosphere.vert";
    mAtmoFragPath = assetsDir / "atmosphere.frag";

    mStarsVertPath = assetsDir / "stars.vert";
    mStarsFragPath = assetsDir / "stars.frag";

    // clang-format off
    const auto resourcePaths = {
        craftMeshPath, mCraftVertPath, mCraftFragPath,
        planetImagePath, mPlanetVertPath, mPlanetFragPath,
        mAtmoVertPath, mAtmoFragPath,
        mStarsVertPath, mStarsFragPath
    };
    // clang-format on

    for (const auto& path : resourcePaths) {

        if (std::filesystem::exists(path)) {
            std::cout << std::format("Found \"{}\".", path.string()) << "\n";
        }

        else {
            std::cerr << std::format("Unable to locate asset: {}.", path.string()) << '\n';
            std::abort();
        }
    };

    Assimp::Importer importer;
    const aiScene*   scene = importer.ReadFile(
        craftMeshPath,
        // clang-format off
        aiProcess_Triangulate
        | aiProcess_PreTransformVertices
        | aiProcess_GenSmoothNormals
        | aiProcess_FlipWindingOrder
        // clang-format on
    );

    if (scene == nullptr || scene->mRootNode == nullptr) {
        // clang-format off
        std::cerr << std::format(
            "{}: Failed during import of mesh/texture assets.",
            std::source_location::current().function_name()
        ) << '\n';
        // clang-format on
        std::abort();
    }

    const std::span meshes(scene->mMeshes, scene->mNumMeshes);
    const std::span materials(scene->mMaterials, scene->mNumMaterials);
    for (const aiMesh* mesh : meshes) {
        aiColor4D color;
        materials[mesh->mMaterialIndex]->Get(AI_MATKEY_COLOR_DIFFUSE, color);
        const std::span vertices(mesh->mVertices, mesh->mNumVertices);
        const std::span normals(mesh->mNormals, mesh->mNumVertices);
        for (const aiFace& face : std::span(mesh->mFaces, mesh->mNumFaces)) {
            for (const unsigned index : std::span(face.mIndices, face.mNumIndices)) {
                const aiVector3D& vertex = vertices[index];
                const aiVector3D& normal = normals[index];
                // clang-format off
                mCraftVertices.push_back({
                    vertex.x, vertex.y, vertex.z,
                    normal.x, normal.y, normal.z,
                    color.r, color.g, color.b
                });
                // clang-format on
            }
        }
    }

    // Fit craft mesh to 1x1x1 bounding box
    Vector3f minPoint = Vector3f::Constant(std::numeric_limits<float>::max());
    Vector3f maxPoint = Vector3f::Constant(std::numeric_limits<float>::lowest());

    for (const auto& vert : mCraftVertices) {
        minPoint = minPoint.cwiseMin(Vector3f(vert.x, vert.y, vert.z));
        maxPoint = maxPoint.cwiseMax(Vector3f(vert.x, vert.y, vert.z));
    }

    const float longestSide = (maxPoint - minPoint).maxCoeff();
    const float modelScale  = (longestSide == 0.0f) ? 1.0f : (1.0f / longestSide);

    for (auto& vert : mCraftVertices) {
        vert.x *= modelScale;
        vert.y *= modelScale;
        vert.z *= modelScale;
    }

    mPlanetVertices = createSphereVertices(kSphereResolution);
    mPlanetImage    = QImage(planetImagePath.string().c_str());

    mAtmoVertices = createSimpleSphereVertices(kSphereResolution);
    mStars        = createStars(kStarCount);
}

} // namespace adcs
