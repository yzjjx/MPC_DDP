#include "mpc_solver.h"

#include "cost_fun.h"
#include "nonlcon.h"

#include <crocoddyl/core/action-base.hpp>
#include <crocoddyl/core/optctrl/shooting.hpp>
#include <crocoddyl/core/solvers/ddp.hpp>
#include <crocoddyl/core/states/euclidean.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace franka_mpc {
namespace {

using ActionData = std::shared_ptr<crocoddyl::ActionDataAbstract>;
using StateModel = std::shared_ptr<crocoddyl::StateVector>;
using VectorRef = Eigen::Ref<const Eigen::VectorXd>;

constexpr double kConstraintTolerance = 1e-6;
constexpr std::size_t kDdpIterations = 60;
constexpr int kConstraintIterations = 12;

class TimedDdp final : public crocoddyl::SolverDDP {
public:
    TimedDdp(const std::shared_ptr<crocoddyl::ShootingProblem>& problem, MpcTiming& timing)
        : crocoddyl::SolverDDP(problem), timing_(timing) {}

private:
    double calcDiff() override
    {
        const ScopedTimer timer(timing_.linearization);
        return crocoddyl::SolverDDP::calcDiff();
    }

    void forwardPass(double step_length) override
    {
        const ScopedTimer timer(timing_.forward_pass);
        crocoddyl::SolverDDP::forwardPass(step_length);
    }

    void backwardPass() override
    {
        const ScopedTimer timer(timing_.backward_pass);
        crocoddyl::SolverDDP::backwardPass();
    }

    MpcTiming& timing_;
};

class RunningAction final : public crocoddyl::ActionModelAbstract {
public:
    RunningAction(const StateModel& state, ControlDynamics& dynamics, const State& reference,
                  const JointVector& effort_limit, const TrackingQ& Q, MpcTiming& timing)
        : crocoddyl::ActionModelAbstract(state, kJoints, 0, kInequalities), dynamics_(dynamics),
          reference_(reference), effort_limit_(effort_limit), Q_(Q), timing_(timing)
    {
        set_g_ub(ConstraintVector::Zero());
    }

    CROCODDYL_BASE_DERIVED_CAST(crocoddyl::ActionModelBase, RunningAction)

    void setPenalty(double penalty) { penalty_ = penalty; }

    double updateMultipliers(const ConstraintVector& g)
    {
        multipliers_ = shiftedMultipliers(g);
        return (multipliers_ - (multipliers_ + g).cwiseMax(0.0)).cwiseAbs().maxCoeff();
    }

    void calc(const ActionData& data, const VectorRef& x, const VectorRef& u) override
    {
        const AugmentedState state = x;
        const JointVector torque = u;
        const auto constraints = nonlcon(torque, effort_limit_);
        const ConstraintVector shifted = shiftedMultipliers(constraints.g);
        {
            const ScopedTimer timer(timing_.integration_step);
            data->xnext = dynamics_.step(state, torque, timing_);
        }
        data->g = constraints.g;
        data->cost = cost_ffun(state, torque, reference_, Q_)
                   + (shifted.squaredNorm() - multipliers_.squaredNorm()) / (2.0 * penalty_);
    }

    void calcDiff(const ActionData& data, const VectorRef& x, const VectorRef& u) override
    {
        const AugmentedState state = x;
        const JointVector torque = u;
        {
            const ScopedTimer timer(timing_.dynamics_jacobian);
            const auto acceleration = dynamics_.accelerationJacobian(state.head<kStateDim>(), torque, timing_);
            const ScopedTimer assembly(timing_.fx_fu_assembly);
            data->Fx.setZero();
            data->Fx.topLeftCorner<kStateDim, kStateDim>().setIdentity();
            data->Fx.block<kJoints, kJoints>(0, kJoints).diagonal().setConstant(kStep);
            data->Fx.block<kJoints, kStateDim>(kJoints, 0) += kStep * acceleration.leftCols<kStateDim>();
            data->Fu.setZero();
            data->Fu.middleRows<kJoints>(kJoints) = kStep * acceleration.rightCols<kJoints>();
            data->Fu.bottomRows<kJoints>().setIdentity();
        }
        const auto& jacobian = nonlcon_jacobian();
        {
            const ScopedTimer timer(timing_.constraint_jacobian);
            data->Gu = jacobian;
            data->Gx.setZero();
        }
        ConstraintVector shifted;
        {
            const ScopedTimer timer(timing_.cost_gradient);
            cost_ffun_gradient(state, torque, reference_, Q_, data->Lx, data->Lu);
            shifted = shiftedMultipliers(nonlcon(torque, effort_limit_).g);
            data->Lu.noalias() += jacobian.transpose() * shifted;
        }
        {
            const ScopedTimer timer(timing_.cost_hessian);
            cost_ffun_hessian(Q_, data->Lxx, data->Lxu, data->Luu);
            const ConstraintVector curvature = penalty_ * (shifted.array() > 0.0).cast<double>().matrix();
            data->Luu.noalias() += jacobian.transpose() * curvature.asDiagonal() * jacobian;
        }
    }

private:
    ConstraintVector shiftedMultipliers(const ConstraintVector& g) const
    {
        return (multipliers_ + penalty_ * g).cwiseMax(0.0);
    }

    ControlDynamics& dynamics_;
    State reference_;
    JointVector effort_limit_;
    const TrackingQ& Q_;
    MpcTiming& timing_;
    ConstraintVector multipliers_ = ConstraintVector::Zero();
    double penalty_ = 0.1;
};

class TerminalAction final : public crocoddyl::ActionModelAbstract {
public:
    TerminalAction(const StateModel& state, const State& reference, const TrackingQ& Q, MpcTiming& timing)
        : crocoddyl::ActionModelAbstract(state, 0), reference_(reference), Q_(Q), timing_(timing)
    {
    }

    CROCODDYL_BASE_DERIVED_CAST(crocoddyl::ActionModelBase, TerminalAction)

    void calc(const ActionData& data, const VectorRef& x, const VectorRef&) override
    {
        data->cost = cost_ffun(x, reference_, Q_);
    }

    void calcDiff(const ActionData& data, const VectorRef& x, const VectorRef&) override
    {
        {
            const ScopedTimer timer(timing_.cost_gradient);
            cost_ffun_gradient(x, reference_, Q_, data->Lx);
        }
        const ScopedTimer timer(timing_.cost_hessian);
        cost_ffun_hessian(Q_, data->Lxx);
    }

private:
    State reference_;
    const TrackingQ& Q_;
    MpcTiming& timing_;
};

}  // namespace

MpcSolver::MpcSolver(const std::string& urdf, const TrackingQ& tracking_q)
    : dynamics_(urdf), effort_limit_(dynamics_.effortLimits()), tracking_q_(tracking_q)
{
    if (!effort_limit_.allFinite() || effort_limit_.minCoeff() <= kConstraintTolerance) {
        throw std::invalid_argument("Invalid Franka torque limits in the URDF");
    }
    if (!tracking_q_.diagonal().allFinite() || tracking_q_.diagonal().minCoeff() < 0.0) {
        throw std::invalid_argument("Q weights must be finite and nonnegative");
    }
}

JointVector MpcSolver::solve(double time, const State& measured, const JointVector& previous_torque,
                             const ReferenceWindow& reference, const TorqueWindow* torque_guess)
{
    timing_ = {};
    const ScopedTimer total_timer(timing_.total);
    if (!std::isfinite(time) || !measured.allFinite() || !previous_torque.allFinite() || !reference.allFinite()) {
        throw std::invalid_argument("Non-finite MPC input");
    }
    // The permitted optimization residual fits inside the actual URDF limit.
    const JointVector limit = effort_limit_.array() - kConstraintTolerance;
    std::vector<Eigen::VectorXd> controls(kIntervals, previous_torque.cwiseMax(-limit).cwiseMin(limit));
    if (result_ && time >= result_->time && time - result_->time < kIntervals * kStep) {
        const int shift = static_cast<int>(std::lround((time - result_->time) / kStep));
        for (int k = 0; k < kIntervals; ++k) {
            const JointVector torque = result_->torque.row(std::min(k + shift, kIntervals - 1)).transpose();
            controls[k] = torque.cwiseMax(-limit).cwiseMin(limit);
        }
    } else if (torque_guess) {
        if (!torque_guess->allFinite()) throw std::invalid_argument("Non-finite torque guess");
        for (int k = 0; k < kIntervals; ++k) {
            const JointVector torque = torque_guess->row(k).transpose();
            controls[k] = torque.cwiseMax(-limit).cwiseMin(limit);
        }
    }

    AugmentedState initial;
    initial << measured, previous_torque;
    const auto setup_start = TimingMetric::Clock::now();
    const auto state = std::make_shared<crocoddyl::StateVector>(kAugmentedDim);
    std::vector<std::shared_ptr<RunningAction>> stages;
    stages.reserve(kIntervals);
    for (int k = 0; k < kIntervals; ++k) {
        stages.push_back(std::make_shared<RunningAction>(state, dynamics_, reference.row(k).transpose(),
                                                         limit, tracking_q_, timing_));
    }
    const std::vector<std::shared_ptr<crocoddyl::ActionModelAbstract>> models(stages.begin(), stages.end());
    const auto terminal = std::make_shared<TerminalAction>(state, reference.bottomRows<1>().transpose(),
                                                           tracking_q_, timing_);
    const auto problem = std::make_shared<crocoddyl::ShootingProblem>(initial, models, terminal);
    // All nodes share Pinocchio data and the per-cycle timers.
    if (problem->get_nthreads() > 1) problem->set_nthreads(1);
    TimedDdp ddp(problem, timing_);
    ddp.set_th_stop(1e-12);
    timing_.problem_setup.recordSince(setup_start);
    const auto rollout = [&] {
        const ScopedTimer timer(timing_.explicit_rollout);
        return problem->rollout_us(controls);
    };

    double penalty = 0.1;
    double previous_violation = std::numeric_limits<double>::infinity();
    bool converged = false;
    for (int outer = 0; outer < kConstraintIterations; ++outer) {
        for (const auto& stage : stages) stage->setPenalty(penalty);
        // Rebuild state guesses from the current initial state and controls only.
        const auto candidate = rollout();
        bool inner_converged;
        {
            const ScopedTimer timer(timing_.ddp);
            inner_converged = ddp.solve(candidate, controls, kDdpIterations, true);
        }
        controls = ddp.get_us();
        double violation = 0.0;
        double complementarity = 0.0;
        for (int k = 0; k < kIntervals; ++k) {
            if (!controls[k].allFinite()) throw std::runtime_error("Non-finite Crocoddyl torque");
            const ConstraintVector g = nonlcon(controls[k], limit).g;
            violation = std::max(violation, g.maxCoeff());
            complementarity = std::max(complementarity, stages[k]->updateMultipliers(g));
        }
        converged = inner_converged && violation <= kConstraintTolerance && complementarity <= kConstraintTolerance;
        if (converged) break;
        if (violation > std::max(kConstraintTolerance, 0.25 * previous_violation)) penalty *= 10.0;
        previous_violation = violation;
    }

    const auto states = rollout();
    MpcResult next;
    next.time = time;
    next.converged = converged;
    next.constraint_violation = 0.0;
    next.cost = cost_ffun(states.back(), reference.bottomRows<1>().transpose(), tracking_q_);
    for (int k = 0; k < kIntervals; ++k) {
        const JointVector torque = controls[k];
        next.constraint_violation = std::max(next.constraint_violation, nonlcon(torque, effort_limit_).g.maxCoeff());
        next.torque.row(k) = torque.transpose();
        next.cost += cost_ffun(states[k], torque, reference.row(k).transpose(), tracking_q_);
    }
    for (int k = 0; k < kNodes; ++k) {
        next.states.row(k) = states[k].head<kStateDim>().transpose();
    }
    if (next.constraint_violation > 0.0 || !next.states.allFinite() || !std::isfinite(next.cost)) {
        throw std::runtime_error("Crocoddyl DDP could not return a finite, torque-feasible rollout");
    }
    result_ = std::move(next);
    return result_->torque.row(0).transpose();
}

JointVector MpcSolver::referenceTorque(const State& state, const JointVector& acceleration)
{
    const JointVector torque = dynamics_.inverseDynamics(state, acceleration);
    if (!torque.allFinite()) throw std::runtime_error("Non-finite Pinocchio reference torque");
    return torque;
}

}  // namespace franka_mpc
