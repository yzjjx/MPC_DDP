#pragma once

#include "Control_Dynamics.h"

#include <optional>

namespace franka_mpc {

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
    MpcSolver(const std::string& urdf, const TrackingQ& tracking_q);

    // Return the first torque in the plan. Each reference row is [q_ref, dq_ref].
    JointVector solve(double time, const State& measured, const JointVector& previous_torque,
                      const ReferenceWindow& reference, const TorqueWindow* torque_guess = nullptr);
    JointVector referenceTorque(const State& state, const JointVector& acceleration);
    const std::optional<MpcResult>& result() const { return result_; }
    const MpcTiming& timing() const { return timing_; }

private:
    ControlDynamics dynamics_;
    JointVector effort_limit_;
    TrackingQ tracking_q_;
    std::optional<MpcResult> result_;
    MpcTiming timing_;
};

}  // namespace franka_mpc
