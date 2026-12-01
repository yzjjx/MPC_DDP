#include "nonlcon.h"

namespace franka_mpc {

ConstraintValues nonlcon(const JointVector& torque, const JointVector& effort_limit)
{
    ConstraintVector g;
    g << -torque - effort_limit, torque - effort_limit;
    // The measured initial state and all subsequent states are set by rollout.
    return {g, Eigen::VectorXd{}};
}

const ConstraintJacobian& nonlcon_jacobian()
{
    static const ConstraintJacobian jacobian = [] {
        ConstraintJacobian matrix = ConstraintJacobian::Zero();
        matrix.topRows<kJoints>().diagonal().setConstant(-1.0);
        matrix.bottomRows<kJoints>().setIdentity();
        return matrix;
    }();
    return jacobian;
}

}  // namespace franka_mpc
