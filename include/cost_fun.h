#pragma once

#include "franka_types.h"

namespace franka_mpc {

inline const TrackingQ kTrackingQ = [] {
    TrackingQ Q;
    Q.diagonal() <<
        1.0,  1.0,  1.0,  1.0,  1.0,  1.0,  10.0,  // Position: J1..J7
        0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01;  // Velocity: J1..J7
    return Q;
}();

// The reference state is [q_ref, dq_ref]. The terminal cost has no torque term.
double cost_ffun(const AugmentedState& x, const State& reference, const TrackingQ& Q);
double cost_ffun(const AugmentedState& x, const JointVector& torque, const State& reference, const TrackingQ& Q);

void cost_ffun_gradient(const AugmentedState& x, const State& reference, const TrackingQ& Q,
                        Eigen::Ref<Eigen::VectorXd> Lx);
void cost_ffun_gradient(const AugmentedState& x, const JointVector& torque, const State& reference, const TrackingQ& Q,
                        Eigen::Ref<Eigen::VectorXd> Lx, Eigen::Ref<Eigen::VectorXd> Lu);
void cost_ffun_hessian(const TrackingQ& Q, Eigen::Ref<Eigen::MatrixXd> Lxx);
void cost_ffun_hessian(const TrackingQ& Q, Eigen::Ref<Eigen::MatrixXd> Lxx, Eigen::Ref<Eigen::MatrixXd> Lxu,
                       Eigen::Ref<Eigen::MatrixXd> Luu);

}  // namespace franka_mpc
