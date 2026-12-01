#include "mpc_solver.h"
#include "cost_fun.h"
#include "examples_common.h"

#include <franka/exception.h>
#include <franka/robot.h>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace fs = std::filesystem;
namespace {
using namespace franka_mpc;
using Joints = std::array<double, kJoints>;
using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::duration<double, std::milli>;
constexpr auto kMaxCommandAge = std::chrono::milliseconds(100);
constexpr char kRobotIp[] = "172.16.0.2";
constexpr char kDefaultTrajectory[] = "Traj_in/circle_R200.txt";

struct Sample {
    double time;
    Joints q, dq;
};

std::vector<Sample> readTrajectory(const fs::path& path)
{
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open " + path.string());
    std::string line;
    std::getline(file, line);  // time_s, q1..q7, dq1..dq7
    std::vector<Sample> samples;
    while (std::getline(file, line)) {
        if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
        std::istringstream row(line);
        Sample s{};
        row >> s.time;
        for (auto& q : s.q) row >> q;
        for (auto& dq : s.dq) row >> dq;
        if (!row || !std::isfinite(s.time) || !Eigen::Map<const JointVector>(s.q.data()).allFinite()
            || !Eigen::Map<const JointVector>(s.dq.data()).allFinite()
            || (!samples.empty() && s.time <= samples.back().time))
            throw std::runtime_error("Invalid trajectory sample " + std::to_string(samples.size() + 1));
        samples.push_back(s);
    }
    if (samples.size() < 2) throw std::runtime_error("Trajectory needs at least two samples");
    const double start = samples.front().time;
    for (auto& s : samples) s.time -= start;
    return samples;
}

struct TrajectoryReference {
    ReferenceWindow states;
    TorqueWindow torque_guess;
};

std::vector<JointVector> precomputeRneaTorqueGuess(const std::vector<Sample>& path, MpcSolver& solver)
{
    std::vector<JointVector> torques;
    torques.reserve(path.size());
    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& sample = path[i];
        const auto& left = path[i == 0 ? i : i - 1];
        const auto& right = path[std::min(i + 1, path.size() - 1)];
        const Eigen::Map<const JointVector> velocity(sample.dq.data());
        const Eigen::Map<const JointVector> left_velocity(left.dq.data());
        const Eigen::Map<const JointVector> right_velocity(right.dq.data());
        const double left_dt = sample.time - left.time;
        const double right_dt = right.time - sample.time;
        JointVector acceleration;
        if (i == 0 || i == path.size() - 1) {
            acceleration = (right_velocity - left_velocity) / (left_dt + right_dt);
        } else {
            // 非均匀时间网格上的中心差分。
            acceleration = (right_dt * (velocity - left_velocity) / left_dt
                          + left_dt * (right_velocity - velocity) / right_dt) / (left_dt + right_dt);
        }
        State x;
        x << Eigen::Map<const JointVector>(sample.q.data()), velocity;
        torques.push_back(solver.referenceTorque(x, acceleration));
    }
    return torques;
}

// 位置和速度使用同一时间戳插值；超出轨迹末尾时保持终点位置，参考速度置零。
TrajectoryReference referenceAt(const std::vector<Sample>& path,
                                const std::vector<JointVector>& torques, double time)
{
    TrajectoryReference reference;
    for (int k = 0; k < kNodes; ++k) {
        const double t = time + k * kStep;
        if (t > path.back().time) {
            reference.states.row(k).head<kJoints>() = Eigen::Map<const JointVector>(path.back().q.data()).transpose();
            reference.states.row(k).tail<kJoints>().setZero();
            if (k < kIntervals) reference.torque_guess.row(k).setZero();
            continue;
        }
        auto right = std::lower_bound(path.begin() + 1, path.end(), t,
            [](const Sample& s, double target) { return s.time < target; });
        const auto& left = *(right - 1);
        const double a = (t - left.time) / (right->time - left.time);
        if (k < kIntervals) {
            const auto index = right - path.begin();
            reference.torque_guess.row(k) = ((1.0 - a) * torques[index - 1] + a * torques[index]).transpose();
        }
        for (int j = 0; j < kJoints; ++j) {
            reference.states(k, j) = left.q[j] + a * (right->q[j] - left.q[j]);
            reference.states(k, kJoints + j) = left.dq[j] + a * (right->dq[j] - left.dq[j]);
        }
    }
    return reference;
}

struct Command {
    Clock::time_point sample_time;
    JointVector torque;
    std::size_t cycle;
};

struct AppliedCommand {
    std::size_t cycle;
    Clock::time_point time;
};

struct SolverSample {
    Sample state;
    JointVector previous_command_torque;
    Clock::time_point received_at;
};

struct CycleTiming {
    double source_time;
    Clock::time_point received_at, start, end;
    MpcTiming mpc;
    double cost, constraint_violation;
    bool converged, published;
    JointVector previous_command_torque, requested_command_torque;
};

void track(franka::Robot& robot, MpcSolver& solver, const std::vector<Sample>& path,
           const std::vector<JointVector>& torques,
           std::vector<Sample>& measured, std::vector<CycleTiming>& timings,
           std::vector<AppliedCommand>& applied,
           std::optional<double>& tracking_origin_s)
{
    const auto initial = robot.readOnce();
    SolverSample latest{{0.0, initial.q, initial.dq},
                        Eigen::Map<const JointVector>(initial.tau_J_d.data()), Clock::now()};
    const JointVector start = Eigen::Map<const JointVector>(path.front().q.data());
    if ((Eigen::Map<const JointVector>(initial.q.data()) - start).cwiseAbs().maxCoeff() > 0.05)
        throw std::runtime_error("Arm is outside the trajectory start tolerance after MoveJ (0.05 rad)");

    // 初次和后续求解共用同一入口：实测 q、dq + 从该时刻开始的参考窗口。
    Command published;
    std::mutex exchange;
    auto solveAndPublish = [&](const SolverSample& snapshot, std::stop_token stop) {
        const auto& sample = snapshot.state;
        State x;
        x << Eigen::Map<const JointVector>(sample.q.data()), Eigen::Map<const JointVector>(sample.dq.data());
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const auto start_time = Clock::now();
        CycleTiming timing{sample.time, snapshot.received_at, start_time, start_time, {}, nan, nan,
                           false, false, snapshot.previous_command_torque, JointVector::Constant(nan)};
        bool solve_started = false;
        try {
            const auto reference = referenceAt(path, torques, sample.time);
            solve_started = true;
            timing.requested_command_torque = solver.solve(sample.time, x, snapshot.previous_command_torque,
                                                            reference.states, &reference.torque_guess);
            const auto& result = *solver.result();
            timing.cost = result.cost;
            timing.constraint_violation = result.constraint_violation;
            timing.converged = result.converged;
            std::lock_guard lock(exchange);
            timing.end = Clock::now();
            if (!stop.stop_requested()) {
                if (timing.end - snapshot.received_at >= kMaxCommandAge) {
                    throw std::runtime_error("Crocoddyl MPC exceeded the 100 ms command age limit");
                }
                published = {snapshot.received_at, timing.requested_command_torque, timings.size()};
                timing.published = true;
            }
        } catch (...) {
            timing.end = Clock::now();
            if (solve_started) timing.mpc = solver.timing();
            timings.push_back(timing);
            throw;
        }
        timing.mpc = solver.timing();
        timings.push_back(timing);
    };
    std::promise<Command> first_command;
    auto ready = first_command.get_future();
    std::atomic<bool> failed{false};
    std::exception_ptr solver_error;
    // 后台按 MPC 采样周期求解。锁仅用于复制数据，FCI 回调使用 try_lock。
    std::jthread worker([&](std::stop_token stop) {
        try {
#ifdef __linux__
            // MoveJ 后创建的线程可能继承实时优先级。DDP 求解使用普通调度。
            sched_param normal{};
            const int error = pthread_setschedparam(pthread_self(), SCHED_OTHER, &normal);
            if (error) throw std::system_error(error, std::generic_category(), "Set MPC worker scheduling");
#endif
            solveAndPublish(latest, stop);
            first_command.set_value(published);
        } catch (...) {
            first_command.set_exception(std::current_exception());
            return;
        }
        try {
            double last_solve = 0.0;
            while (!stop.stop_requested()) {
                SolverSample snapshot;
                {
                    std::lock_guard lock(exchange);
                    snapshot = latest;
                }
                // Account for rounding when accumulating FCI periods in seconds.
                if (snapshot.state.time - last_solve + 1e-9 < kStep) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
                solveAndPublish(snapshot, stop);
                last_solve = snapshot.state.time;
            }
        } catch (...) {
            if (!stop.stop_requested()) {
                solver_error = std::current_exception();
                failed.store(true);
            }
        }
    });

    Command active = ready.get();
    double time = 0.0;
    bool stale = false;
    robot.control([&](const franka::RobotState& state, franka::Duration period) -> franka::Torques {
        const auto received_at = Clock::now();
        time += period.toSec();
        if (!tracking_origin_s) tracking_origin_s = state.time.toSec() - time;
        const Sample sample{time, state.q, state.dq};
        if (measured.size() < measured.capacity()) measured.push_back(sample);
        {
            std::unique_lock lock(exchange, std::try_to_lock);
            if (lock.owns_lock()) {
                latest = {sample, Eigen::Map<const JointVector>(state.tau_J_d.data()), received_at};
                active = published;
            }
        }
        // 从当前指令使用的状态采样时刻起，最多沿用一个最低控制频率对应的周期。
        stale = received_at - active.sample_time >= kMaxCommandAge;
        Joints command{};
        if (failed.load() || stale)
            return franka::MotionFinished(franka::Torques(command));

        // Record only the first FCI callback that uses each new MPC command.
        if (applied.size() < applied.capacity() && (applied.empty() || applied.back().cycle != active.cycle)) {
            applied.push_back({active.cycle, received_at});
        }
        // MPC 已按 FCI 命令力矩求解，重力由机器人补偿。
        Eigen::Map<JointVector>(command.data()) = active.torque;
        franka::Torques torque(command);
        if (time >= path.back().time) return franka::MotionFinished(torque);
        return torque;
    }, true);  // 启用 libfranka 力矩变化率限制

    worker.request_stop();
    worker.join();
    if (solver_error) std::rethrow_exception(solver_error);
    if (stale) throw std::runtime_error("MPC missed its update deadline");
}

void writeJointColumns(std::ostream& file, const std::string& prefix)
{
    for (int j = 1; j <= kJoints; ++j) file << '\t' << prefix << j << "_Nm";
}

template<class Values>
void writeValues(std::ostream& file, const Values& values)
{
    for (double value : values) file << '\t' << value;
}

void writeTimings(const fs::path& output, const std::vector<CycleTiming>& timings,
                  const std::vector<AppliedCommand>& applied)
{
    constexpr std::array metrics{
        std::pair{"mpc_solve", &MpcTiming::total},
        std::pair{"ddp_solve", &MpcTiming::ddp},
        std::pair{"explicit_rollout", &MpcTiming::explicit_rollout},
        std::pair{"ddp_forward_pass", &MpcTiming::forward_pass},
        std::pair{"ddp_backward_pass", &MpcTiming::backward_pass},
        std::pair{"integration_step", &MpcTiming::integration_step},
        std::pair{"dynamics_jacobian", &MpcTiming::dynamics_jacobian},
        std::pair{"constraint_jacobian", &MpcTiming::constraint_jacobian},
        std::pair{"cost_gradient", &MpcTiming::cost_gradient},
        std::pair{"cost_hessian", &MpcTiming::cost_hessian},
        std::pair{"problem_setup", &MpcTiming::problem_setup},
        std::pair{"ddp_linearization", &MpcTiming::linearization},
        std::pair{"cpu_aba", &MpcTiming::aba},
        std::pair{"cpu_euler_update", &MpcTiming::euler_update},
        std::pair{"cpu_aba_derivatives", &MpcTiming::aba_derivatives},
        std::pair{"cpu_fx_fu_assembly", &MpcTiming::fx_fu_assembly},
    };
    std::ofstream file;
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.open(output);
    file << "cycle\tsource_time_s\tcycle_compute_ms\tcommand_age_ms\tupdate_period_ms\tcontrol_hz"
            "\tcycle_total_ms\tmpc_control_hz"
            "\trollout_total_ms\trollout_total_calls";
    for (const auto& [name, member] : metrics) file << '\t' << name << "_ms\t" << name << "_calls";
    file << "\tcost\tconstraint_violation\tconverged\tpublished";
    writeJointColumns(file, "previous_command_tau");
    writeJointColumns(file, "mpc_command_tau");
    file << '\n' << std::fixed << std::setprecision(9);
    std::optional<Clock::time_point> previous;
    std::size_t applied_index = 0;
    for (std::size_t i = 0; i < timings.size(); ++i) {
        const auto& t = timings[i];
        file << i + 1 << '\t' << t.source_time << '\t' << Milliseconds(t.end - t.start).count()
             << '\t' << Milliseconds(t.end - t.received_at).count();
        if (t.published && previous && t.end > *previous) {
            const double period_ms = Milliseconds(t.end - *previous).count();
            file << '\t' << period_ms << '\t' << 1000.0 / period_ms;
        } else {
            file << "\tnan\tnan";
        }
        double cycle_total_ms = std::numeric_limits<double>::quiet_NaN();
        if (applied_index < applied.size() && applied[applied_index].cycle == i) {
            if (applied_index > 0) {
                cycle_total_ms = Milliseconds(applied[applied_index].time - applied[applied_index - 1].time).count();
            }
            ++applied_index;
        }
        if (cycle_total_ms > 0.0) {
            file << '\t' << cycle_total_ms << '\t' << 1000.0 / cycle_total_ms;
        } else {
            file << "\tnan\tnan";
        }
        const auto& explicit_rollout = t.mpc.explicit_rollout;
        const auto& forward = t.mpc.forward_pass;
        file << '\t' << Milliseconds(explicit_rollout.elapsed + forward.elapsed).count()
             << '\t' << explicit_rollout.calls + forward.calls;
        for (const auto& [name, member] : metrics) {
            const auto& metric = t.mpc.*member;
            file << '\t' << Milliseconds(metric.elapsed).count() << '\t' << metric.calls;
        }
        file << '\t' << t.cost << '\t' << t.constraint_violation
             << '\t' << t.converged << '\t' << t.published;
        writeValues(file, t.previous_command_torque);
        writeValues(file, t.requested_command_torque);
        file << '\n';
        if (t.published) previous = t.end;
    }
    file.close();
}

void writeFault(const fs::path& output, const char* phase, const std::exception& error,
                const std::optional<double>& tracking_origin_s)
{
    std::ofstream file;
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.open(output);
    file << "# phase=" << phase << '\n';
    std::istringstream message(error.what());
    for (std::string line; std::getline(message, line); ) file << "# " << line << '\n';
    file << "robot_time_s\ttracking_time_s\tcontrol_command_success_rate";
    for (const char* axis : {"x", "y", "z", "roll", "pitch", "yaw"})
        file << "\tcartesian_collision_" << axis;
    file << "\tO_F_ext_x_N\tO_F_ext_y_N\tO_F_ext_z_N\tO_M_ext_x_Nm\tO_M_ext_y_Nm\tO_M_ext_z_Nm";
    writeJointColumns(file, "tau_ext_hat_filtered");
    writeJointColumns(file, "sent_tau");
    file << '\n' << std::fixed << std::setprecision(9);
    if (const auto* control = dynamic_cast<const franka::ControlException*>(&error)) {
        // Each SDK row pairs the rate-limited command at n with the state at n+1.
        for (const auto& record : control->log) {
            const auto& s = record.state;
            const double t = s.time.toSec();
            file << t << '\t';
            if (tracking_origin_s) file << t - *tracking_origin_s;
            else file << "nan";
            file << '\t' << s.control_command_success_rate;
            writeValues(file, s.cartesian_collision);
            writeValues(file, s.O_F_ext_hat_K);
            writeValues(file, s.tau_ext_hat_filtered);
            writeValues(file, record.command.torques.tau_J);
            file << '\n';
        }
    }
    file.close();
}

std::string runTimestamp()
{
    const auto now = std::chrono::system_clock::now();
    const auto seconds = std::chrono::floor<std::chrono::seconds>(now);
    const auto stamp = std::chrono::system_clock::to_time_t(seconds);
    std::ostringstream out;
    out << std::put_time(std::localtime(&stamp), "%Y%m%d_%H%M%S") << '_'
        << std::setfill('0') << std::setw(9)
        << std::chrono::duration_cast<std::chrono::nanoseconds>(now - seconds).count();
    return out.str();
}

void writeSamples(std::ostream& file, const std::vector<Sample>& samples)
{
    file << "time_s";
    for (int j = 1; j <= kJoints; ++j) file << "\tq" << j << "_rad";
    for (int j = 1; j <= kJoints; ++j) file << "\tdq" << j << "_rad_s";
    file << '\n' << std::fixed << std::setprecision(9);
    for (const auto& s : samples) {
        file << s.time;
        for (double q : s.q) file << '\t' << q;
        for (double dq : s.dq) file << '\t' << dq;
        file << '\n';
    }
}
}  // namespace

int main(int argc, char** argv)
{
    constexpr std::string_view usage = "Usage: franka_mpc [trajectory.txt [panda.urdf]]\n";
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        std::cout << usage;
        return 0;
    }
    if (argc > 3) {
        std::cerr << usage;
        return 1;
    }
    try {
        const fs::path root = FRANKA_PROJECT_DIR;
        const fs::path urdf = argc == 3 ? fs::path(argv[2]) : root / "urdf/Panda_nohand.urdf";
        const fs::path input = argc >= 2 ? fs::path(argv[1]) : root / kDefaultTrajectory;
        const auto path = readTrajectory(input);
        const auto directory = root / "Traj_out";
        fs::create_directories(directory);
        const auto run_name = input.stem().string() + "_" + runTimestamp();
        const auto output = directory / (run_name + "_actual.txt");
        const auto timing_directory = root / "Time_out";
        fs::create_directories(timing_directory);
        const auto timing_output = timing_directory / (run_name + "_timing.txt");
        const auto fault_output = timing_directory / (run_name + "_fault.txt");
        const auto& Q = franka_mpc::kTrackingQ;
        franka_mpc::MpcSolver solver(urdf.string(), Q);
        std::cout << "Tracking Q diagonal [q1..q7, dq1..dq7]: " << Q.diagonal().transpose() << '\n';
        // Generate the RNEA torque seed before connecting to the robot.
        const auto reference_torques = precomputeRneaTorqueGuess(path, solver);
        std::vector<Sample> measured;
        std::vector<CycleTiming> timings;
        timings.reserve(static_cast<std::size_t>(std::ceil(path.back().time / franka_mpc::kStep)) + 1);
        std::vector<AppliedCommand> applied;
        applied.reserve(timings.capacity());
        // FCI 周期最短为 1 ms，提前分配整段记录的空间。
        measured.reserve(static_cast<std::size_t>(std::ceil(path.back().time * 1000)) + 3);
        std::exception_ptr control_error;
        std::optional<double> tracking_origin_s;
        const char* phase = "setup";
        try {
            franka::Robot robot(kRobotIp);
            setDefaultBehavior(robot);
            constexpr double movej_speed_factor = 0.1;
            MotionGenerator movej(movej_speed_factor, path.front().q);
            std::cout << "MoveJ to trajectory start (speed factor " << movej_speed_factor << ")" << std::endl;
            phase = "MoveJ";
            robot.control(movej);
            std::cout << "MoveJ finished, starting MPC tracking" << std::endl;
            phase = "MPC";
            track(robot, solver, path, reference_torques, measured, timings, applied, tracking_origin_s);
        } catch (const std::exception& e) {
            control_error = std::current_exception();
            try {
                writeFault(fault_output, phase, e, tracking_origin_s);
                std::cerr << "Fault log: " << fault_output << '\n';
            } catch (const std::exception& save_error) {
                std::cerr << "Cannot write " << fault_output << ": " << save_error.what() << '\n';
            }
        }
        if (!timings.empty()) {
            writeTimings(timing_output, timings, applied);
            std::cout << timings.size() << " MPC cycles: " << timing_output << '\n';
        }
        if (!measured.empty()) {
            std::ofstream file;
            file.exceptions(std::ios::failbit | std::ios::badbit);
            file.open(output);
            writeSamples(file, measured);
            file.close();
            std::cout << measured.size() << " measured samples: " << output << '\n';
        }
        if (control_error) std::rethrow_exception(control_error);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
