module;
#include "glsimwidget.hpp"
export module adcs.GLSimWidget;

// missing symbol workaround; main should use this instead of including Eigen itself
// remove if possible!
export namespace Eigen {
// NOLINTBEGIN(misc-include-cleaner)
using Eigen::AngleAxisf;
using Eigen::Matrix3f;
using Eigen::Quaternionf;
using Eigen::Vector3f;
} // namespace Eigen

export namespace adcs {
using adcs::GLSimWidget;
using adcs::Scene;
using adcs::TexVertex;
using adcs::Vertex;
// NOLINTEND(misc-include-cleaner)
} // namespace adcs
