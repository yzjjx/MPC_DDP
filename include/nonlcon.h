#pragma once

#include "franka_types.h"

namespace franka_mpc {

inline constexpr int kInequalities = 2 * kJoints;
using ConstraintVector = Eigen::Matrix<double, kInequalities, 1>;
using ConstraintJacobian = Eigen::Matrix<double, kInequalities, kJoints>;

struct ConstraintValues {
    ConstraintVector g;    // g <= 0
    Eigen::VectorXd geq;   // geq == 0
};

ConstraintValues nonlcon(const JointVector& torque, const JointVector& effort_limit);
const ConstraintJacobian& nonlcon_jacobian();

}  // namespace franka_mpc
