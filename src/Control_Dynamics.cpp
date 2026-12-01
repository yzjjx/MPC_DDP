#include "Control_Dynamics.h"

#include <pinocchio/algorithm/aba-derivatives.hpp>
#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <array>
#include <stdexcept>

namespace franka_mpc {
namespace {

constexpr double kHalfStep = 0.5 * kStep;

template <typename Flow>
std::array<State, 4> rk4Slopes(const State& x, Flow flow)
{
    const State k1 = flow(x);
    const State k2 = flow(x + kHalfStep * k1);
    const State k3 = flow(x + kHalfStep * k2);
    const State k4 = flow(x + kStep * k3);
    return {k1, k2, k3, k4};
}

template <typename Value>
Value rk4Increment(const std::array<Value, 4>& slopes)
{
    return (kStep / 6.0) * (slopes[0] + 2.0 * (slopes[1] + slopes[2]) + slopes[3]);
}

pinocchio::Model loadModel(const std::string& urdf)
{
    pinocchio::Model model;
    pinocchio::urdf::buildModel(urdf, model);
    if (model.nq != kJoints || model.nv != kJoints) {
        throw std::invalid_argument("Expected a seven-joint Franka URDF");
    }
    model.gravity.setZero();
    return model;
}

}  // namespace

ControlDynamics::ControlDynamics(const std::string& urdf) : model_(loadModel(urdf)), data_(model_)
{
}

AugmentedState ControlDynamics::step(const AugmentedState& x, const JointVector& u)
{
    const State state = x.head<kStateDim>();
    const auto slopes = rk4Slopes(state, [&](const State& stage) {
        const auto q = stage.head<kJoints>();
        const auto dq = stage.tail<kJoints>();
        State slope;
        slope << dq, pinocchio::aba(model_, data_, q, dq, u);
        return slope;
    });
    AugmentedState next;
    next << state + rk4Increment(slopes), u;
    return next;
}

ControlDynamics::StepJacobian ControlDynamics::stepJacobian(const State& x, const JointVector& u)
{
    std::array<StepJacobian, 4> slopes;
    std::size_t stage_index = 0;
    rk4Slopes(x, [&](const State& stage) {
        const auto q = stage.head<kJoints>();
        const auto dq = stage.tail<kJoints>();
        pinocchio::computeABADerivatives(model_, data_, q, dq, u);
        auto& jacobian = slopes[stage_index++];
        jacobian.topRows<kJoints>().setZero();
        jacobian.block<kJoints, kJoints>(0, kJoints).setIdentity();
        jacobian.block<kJoints, kJoints>(kJoints, 0) = data_.ddq_dq;
        jacobian.block<kJoints, kJoints>(kJoints, kJoints) = data_.ddq_dv;
        jacobian.bottomRightCorner<kJoints, kJoints>() = data_.Minv.selfadjointView<Eigen::Upper>();
        State slope;
        slope << dq, data_.ddq;
        return slope;
    });

    // Each intermediate state depends on the preceding slope through its RK4 stage offset.
    const auto propagate = [](StepJacobian& current, const StepJacobian& previous, double offset) {
        const Eigen::Matrix<double, kStateDim, kStateDim> state_jacobian = current.leftCols<kStateDim>();
        current.noalias() += offset * state_jacobian * previous;
    };
    propagate(slopes[1], slopes[0], kHalfStep);
    propagate(slopes[2], slopes[1], kHalfStep);
    propagate(slopes[3], slopes[2], kStep);

    StepJacobian jacobian = rk4Increment(slopes);
    jacobian.leftCols<kStateDim>().diagonal().array() += 1.0;
    return jacobian;
}

JointVector ControlDynamics::effortLimits() const
{
#if PINOCCHIO_VERSION_AT_LEAST(4, 0, 0)
    return model_.upperEffortLimit;
#else
    return model_.effortLimit;
#endif
}

JointVector ControlDynamics::inverseDynamics(const State& x, const JointVector& acceleration)
{
    return pinocchio::rnea(model_, data_, x.head<kJoints>(), x.tail<kJoints>(), acceleration);
}

}  // namespace franka_mpc
