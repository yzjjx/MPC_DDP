#pragma once

#include <chrono>
#include <cstddef>

namespace franka_mpc {

struct TimingMetric {
    using Clock = std::chrono::steady_clock;
    Clock::duration elapsed{};
    std::size_t calls = 0;

    void recordSince(Clock::time_point start) {
        elapsed += Clock::now() - start;
        ++calls;
    }
};

class ScopedTimer {
public:
    explicit ScopedTimer(TimingMetric& metric) : metric_(metric) {}
    ScopedTimer(const ScopedTimer&) = delete;
    ScopedTimer& operator=(const ScopedTimer&) = delete;
    ~ScopedTimer() { metric_.recordSince(start_); }

private:
    TimingMetric& metric_;
    const TimingMetric::Clock::time_point start_ = TimingMetric::Clock::now();
};

struct MpcTiming {
    TimingMetric total, ddp, explicit_rollout, forward_pass, backward_pass;
    TimingMetric integration_step, dynamics_jacobian, constraint_jacobian, cost_gradient, cost_hessian;
    // Nested wall times. linearization covers one full SolverDDP::calcDiff call.
    TimingMetric problem_setup, linearization, aba, euler_update, aba_derivatives, fx_fu_assembly;
};

}  // namespace franka_mpc
