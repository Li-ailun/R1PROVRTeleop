// Compare the two real OCS2 problems at the same upper-body configuration.
// No ROS graph, controller_manager, or hardware is involved.
#include <ocs2_core/soft_constraint/StateSoftConstraint.h>
#include <ocs2_ddp/GaussNewtonDDP_MPC.h>
#include <ocs2_mobile_manipulator/MobileManipulatorInterface.h>
#include <ocs2_mobile_manipulator/MobileManipulatorPreComputation.h>
#include <iostream>
#include <stdexcept>

using namespace ocs2;
using namespace ocs2::mobile_manipulator;

static void check(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}

static VectorFunctionLinearApproximation evaluate(MobileManipulatorInterface& robot,
                                                  const vector_t& x, const std::string& name) {
    const auto& problem = robot.getOptimalControlProblem();
    auto& pre = *problem.preComputationPtr;
    pre.request(Request::SoftConstraint + Request::Approximation, 10., x, vector_t::Zero(x.size()));
    auto& term = problem.stateSoftConstraintPtr->get<StateSoftConstraint>(name).get();
    auto result = term.getLinearApproximation(10., x, pre);
    check(result.f.isApprox(term.getValue(10., x, pre), 1e-7), name + " value mismatch");
    return result;
}

static vector_t currentTargets(MobileManipulatorInterface& robot, const vector_t& x) {
    auto& pre = *robot.getOptimalControlProblem().preComputationPtr;
    pre.request(Request::SoftConstraint, 10., x, vector_t::Zero(x.size()));
    const auto& pin = cast<MobileManipulatorPreComputation>(pre).getPinocchioInterface();
    vector_t target(21);
    int offset = 0;
    for (const auto* frame : {"left_gripper_center", "right_gripper_center", "torso_link4"}) {
        const auto& pose = pin.getData().oMf[pin.getModel().getFrameId(frame)];
        target.segment<3>(offset) = pose.translation();
        target.segment<4>(offset+3) = Eigen::Quaterniond(pose.rotation()).coeffs();
        offset += 7;
    }
    return target;
}

int main(int argc, char** argv) try {
    check(argc == 5, "usage: check_three_targets FIXED_TASK MOBILE_TASK URDF CACHE");
    const std::string cache(argv[4]);
    MobileManipulatorInterface fixed(argv[1], cache + "/fixed", argv[3]);
    MobileManipulatorInterface mobile(argv[2], cache + "/mobile", argv[3]);
    const auto& info = fixed.getManipulatorModelInfo();
    const auto& ref = mobile.getManipulatorModelInfo();
    check(info.armDim == 18 && info.inputDim == 18 && info.stateDim == 18, "incorrect fixed dimensions");
    check(ref.armDim == 18 && ref.inputDim == 21 && ref.stateDim == 21, "incorrect mobile dimensions");
    check(info.dofNames == ref.dofNames && info.dofNames.at(2) == "torso_joint3", "joint ordering");
    check(!fixed.getDynamicBaseReference() && mobile.getDynamicBaseReference(), "base cost selection");
    vector_t q = fixed.getInitialState();
    vector_t x = mobile.getInitialState();
    check(q.isApprox(x.tail(18)), "different home postures");
    x.head<3>() << 0.3, -0.7, 0.91;
    fixed.captureElbowDirectionReference(q, 0.);
    mobile.captureElbowDirectionReference(x, 0.);
    // The normalized reference and the epsilon-regularized direction differ
    // slightly even at the captured pose (directionEpsilon = 1 mm).
    const auto entry = evaluate(fixed, q, "elbowDirection");
    std::cout << "Entry residual " << entry.f.norm() << "\n";
    check(entry.f.norm() < 1e-4, "elbow entry pose");
    q(2) += 0.15;  // Changing torso_joint3 must never be interpreted as changing base yaw.
    q(6) += 0.12;
    q(14) += 0.06;
    x.tail(18) = q;
    for (const std::string name : {"bodyWorkspace", "elbowDirection"}) {
        const auto a = evaluate(fixed, q, name);
        const auto b = evaluate(mobile, x, name);
        matrix_t R = matrix_t::Identity(6, 6);
        if (name == "elbowDirection") {
            const auto rotation = Eigen::AngleAxisd(x(2), Eigen::Vector3d::UnitZ()).toRotationMatrix();
            R.topLeftCorner<3,3>() = rotation;
            R.bottomRightCorner<3,3>() = rotation;
        }
        check((R*a.f - b.f).norm() < 1e-7, name + " changed when fixing the base");
        check((R*a.dfdx - b.dfdx.rightCols(18)).norm() < 1e-6, name + " upper-body Jacobian");
        for (int i = 0; i < 18; ++i) {
            vector_t step = vector_t::Unit(18, i) * 1e-6;
            vector_t numeric = (evaluate(fixed, q+step, name).f - evaluate(fixed, q-step, name).f) / 2e-6;
            check((numeric - a.dfdx.col(i)).norm() < 1e-5, name + " derivative " + std::to_string(i));
        }
    }
    fixed.captureElbowDirectionReference(q, 10.);
    check(evaluate(fixed, q, "elbowDirection").f.norm() < 1e-4, "re-arm elbow reference");
    vector_t target = currentTargets(fixed, q);
    auto manager = fixed.getReferenceManagerPtr();
    target(0) += 0.01;
    target(8) -= 0.02;
    target(16) += 0.03;
    manager->setTargetTrajectories(TargetTrajectories({10.0}, {target}, {vector_t::Zero(18)}));
    manager->preSolverRun(10., 11., q);
    const auto arms = evaluate(fixed, q, "endEffector");
    const auto body = evaluate(fixed, q, "bodyTracking");
    check(std::abs(arms.f(0) + .01) < 1e-7 && std::abs(arms.f(7) - .02) < 1e-7 &&
          std::abs(body.f(2) + .03) < 1e-7, "three target offsets");
    fixed.setPostureNominalState(q);
    GaussNewtonDDP_MPC mpc(fixed.mpcSettings(), fixed.ddpSettings(), fixed.getRollout(),
                           fixed.getOptimalControlProblem(), fixed.getInitializer());
    mpc.getSolverPtr()->setReferenceManager(manager);
    check(mpc.run(10., q), "fixed-base MPC failed");
    const auto policy = mpc.getSolverPtr()->primalSolution(10.3);
    check(policy.stateTrajectory_.size() > 1 && !policy.inputTrajectory_.empty(), "empty policy");
    for (const auto& seq : {&policy.stateTrajectory_, &policy.inputTrajectory_})
        for (const auto& point : *seq)
            check(point.size() == 18 && point.allFinite(), "invalid fixed-base policy");
    check((policy.stateTrajectory_.back() - q).norm() > 1e-6, "policy never moves");
    std::cout << "PASS: 18D/21D kinematics, elbow recapture, workspace, 3 poses, 18D MPC policy\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
}
