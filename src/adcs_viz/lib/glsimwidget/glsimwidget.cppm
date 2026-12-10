module;
#include "glsimwidget.hpp"
export module adcs.GLSimWidget;

// missing symbol workaround; main should use this instead of including Eigen itself
// remove if possible!
export namespace Eigen {
    using Eigen::AngleAxisf;
    using Eigen::Matrix3f;
    using Eigen::Quaternionf;
    using Eigen::Vector3f;
}

export namespace adcs {
    using adcs::Scene;
    using adcs::Vertex;
    using adcs::TexVertex;
    using adcs::GLSimWidget;
}
