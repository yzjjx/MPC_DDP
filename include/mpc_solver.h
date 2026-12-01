#pragma once

#include "Control_Dynamics.h"

#include <chrono>
#include <cstddef>
#include <optional>

namespace franka_mpc {

struct TimingMetric {
    std::chrono::steady_clock::duration elapsed{};
    std::size_t calls = 0;
};

struct MpcTiming {
    TimingMetric total, ddp, explicit_rollout, forward_pass, backward_pass;
    TimingMetric integration_step, dynamics_jacobian, constraint_jacobian, cost_gradient, cost_hessian;
};

struct MpcResult {
    ReferenceWindow states;  // Predicted [q, dq], starting with the measurement.
    TorqueWindow torque;
    double time;
    double cost;
    double constraint_violation;
    bool converged;
};

class MpcSolver {
public:
    explicit MpcSolver(const std::string& urdf);

    // Return the first torque in the plan. Each reference row is [q_ref, dq_ref].
    JointVector solve(double time, const State& measured, const JointVector& previous_torque,
                      const ReferenceWindow& reference, const TorqueWindow* torque_guess = nullptr);
    JointVector referenceTorque(const State& state, const JointVector& acceleration);
    const std::optional<MpcResult>& result() const { return result_; }
    const MpcTiming& timing() const { return timing_; }

private:
    ControlDynamics dynamics_;
    JointVector effort_limit_;
    std::optional<MpcResult> result_;
    MpcTiming timing_;
};

}  // namespace franka_mpc
