#include <Eigen/Dense>
#include <QImage>
#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLExtraFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLTexture>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <cmath>
#include <filesystem>
#include <mutex>
#include <numbers>

using Eigen::Matrix4f;
using Eigen::Quaternionf;
using Eigen::Vector3f;

namespace adcs {

struct Pose {
    Vector3f    position = Vector3f::Zero();
    Quaternionf rotation = Quaternionf::Identity();
    Vector3f    scale    = Vector3f::Ones();
};

struct Scene {
    Pose       spacecraft;
    Pose       planet;
    Pose       camera;
    std::mutex mutex;
};

struct SimpleVertex {
    float x, y, z;
};

struct Star {
    float x, y, z;
    float size, tint;
};

struct Vertex {
    float x, y, z;
    float nx, ny, nz;
    float r, g, b;
};

struct TexVertex {
    float x, y, z;
    float nx, ny, nz;
    float u, v;
};

class GLSimWidget : public QOpenGLWidget, protected QOpenGLExtraFunctions {

    Q_OBJECT

    // Util
    const float& pi = std::numbers::pi_v<float>;

    // Spacecraft
    std::vector<Vertex>      mCraftVertices;
    QOpenGLVertexArrayObject mCraftVAO;
    QOpenGLBuffer            mCraftVBO { QOpenGLBuffer::VertexBuffer };
    QMatrix4x4               mCraftMVPMatrix;

    std::filesystem::path mCraftVertPath;
    std::filesystem::path mCraftFragPath;
    QOpenGLShaderProgram  mCraftProgram;

    // Planet
    std::vector<TexVertex>   mPlanetVertices;
    QOpenGLVertexArrayObject mPlanetVAO;
    QOpenGLBuffer            mPlanetVBO { QOpenGLBuffer::VertexBuffer };
    QOpenGLTexture           mPlanetTex { QOpenGLTexture::Target2D };
    QImage                   mPlanetImage;
    QMatrix4x4               mPlanetMVPMatrix;

    std::filesystem::path mPlanetVertPath;
    std::filesystem::path mPlanetFragPath;
    QOpenGLShaderProgram  mPlanetProgram;

    // Atmosphere
    std::vector<SimpleVertex> mAtmoVertices;
    QOpenGLVertexArrayObject  mAtmoVAO;
    QOpenGLBuffer             mAtmoVBO { QOpenGLBuffer::VertexBuffer };
    QMatrix4x4                mAtmoMVPMatrix;

    std::filesystem::path mAtmoVertPath;
    std::filesystem::path mAtmoFragPath;
    QOpenGLShaderProgram  mAtmoProgram;

    // Stars
    std::vector<Star>        mStars;
    QOpenGLVertexArrayObject mStarsVAO;
    QOpenGLBuffer            mStarsVBO { QOpenGLBuffer::VertexBuffer };
    QMatrix4x4               mStarsMVPMatrix;

    std::filesystem::path mStarsVertPath;
    std::filesystem::path mStarsFragPath;
    QOpenGLShaderProgram  mStarsProgram;

    // Camera & Scene
    Scene&   mScene;
    Matrix4f mProjectionMatrix = Matrix4f::Zero();

    static constexpr float kCameraVertFovDeg = 70.0f;
    static constexpr float kCameraVertFovRad = kCameraVertFovDeg * std::numbers::pi_v<float> / 180.0f;
    static constexpr float kCameraNearPlane  = 1.0f;
    static constexpr float kCameraFarPlane   = 5.0e7f;
    // use vertical FOV to compute distance from camera where screen height = 2 world units (+-1)
    const float mFocalDistance = 1.0f / std::tan(kCameraVertFovRad / 2);

    [[nodiscard]] TexVertex              createSphereVertex (float phi, float theta) const;
    [[nodiscard]] std::vector<TexVertex> createSphereVertices (unsigned resolution);

    [[nodiscard]] static SimpleVertex       createSimpleSphereVertex (float phi, float theta);
    [[nodiscard]] std::vector<SimpleVertex> createSimpleSphereVertices (unsigned resolution) const;

    [[nodiscard]] std::vector<Star> createStars (size_t count) const;

    void initializeGL () override;
    void paintGL () override;

public:
    GLSimWidget (Scene& aScene);
};

} // namespace adcs
