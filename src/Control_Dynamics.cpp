#include "Control_Dynamics.h"

#include <pinocchio/algorithm/aba-derivatives.hpp>
#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <stdexcept>

namespace franka_mpc {
namespace {

using JointArray = Eigen::Array<double, kJoints, 1>;

// Gaz-logistic parameters from the Franka reference project's
// controller_plot/models/franka_symbolic/panda_rigid_body_tree.mat.
const JointArray kFrictionAmplitude =
    (JointArray() << 0.54615, 0.87224, 0.64068, 1.2794, 0.83904, 0.30301, 0.56489).finished();
const JointArray kFrictionSlope =
    (JointArray() << 5.1181, 9.0657, 10.136, 5.5903, 8.3469, 17.133, 10.336).finished();
const JointArray kFrictionVelocityOffset =
    (JointArray() << 0.039533, 0.025882, -0.046070, 0.036194, 0.026226, -0.021047, 0.0035526).finished();
const JointArray kFrictionActivationAtRest = (0.5 * kFrictionSlope * kFrictionVelocityOffset).tanh();

JointArray frictionActivation(const Eigen::Ref<const JointVector>& velocity)
{
    // Evaluate the logistic curve using tanh to avoid exponent overflow.
    return (0.5 * kFrictionSlope * (velocity.array() + kFrictionVelocityOffset)).tanh();
}

JointVector frictionTorque(const JointArray& activation)
{
    return (0.5 * kFrictionAmplitude * (activation - kFrictionActivationAtRest)).matrix();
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
    const auto q = x.head<kJoints>();
    const auto dq = x.segment<kJoints>(kJoints);
    const JointVector net_torque = u - frictionTorque(frictionActivation(dq));
    const JointVector ddq = pinocchio::aba(model_, data_, q, dq, net_torque);
    AugmentedState next;
    next << q + kStep * dq, dq + kStep * ddq, u;
    return next;
}

ControlDynamics::AccelerationJacobian ControlDynamics::accelerationJacobian(const State& x,
                                                                             const JointVector& u)
{
    const auto dq = x.tail<kJoints>();
    const JointArray activation = frictionActivation(dq);
    const JointVector net_torque = u - frictionTorque(activation);
    pinocchio::computeABADerivatives(model_, data_, x.head<kJoints>(), dq, net_torque);
    const JointVector friction_derivative =
        (0.25 * kFrictionAmplitude * kFrictionSlope * (1.0 - activation.square())).matrix();
    AccelerationJacobian jacobian;
    jacobian.leftCols<kJoints>() = data_.ddq_dq;
    jacobian.rightCols<kJoints>() = data_.Minv.selfadjointView<Eigen::Upper>();
    // Add the chain-rule contribution from the velocity-dependent net torque.
    jacobian.middleCols<kJoints>(kJoints) =
        data_.ddq_dv - jacobian.rightCols<kJoints>() * friction_derivative.asDiagonal();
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
    const auto dq = x.tail<kJoints>();
    return pinocchio::rnea(model_, data_, x.head<kJoints>(), dq, acceleration)
         + frictionTorque(frictionActivation(dq));
}

}  // namespace franka_mpc
