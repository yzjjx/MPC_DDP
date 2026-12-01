# Franka 单重打靶 DDP MPC

工程提供 C++ Franka FCI 力矩控制入口，依赖 Eigen、Pinocchio、Crocoddyl 和 libfranka。每轮调用从实测状态生成单条前向轨迹，并将该轨迹和力矩初值交给 `crocoddyl::SolverDDP`。反向递推和线搜索由 Crocoddyl 负责。该求解器使用动力学一阶线性化和二次代价近似。[Crocoddyl 3.2.1 DDP 源码](https://github.com/loco-3d/crocoddyl/blob/v3.2.1/src/core/solvers/ddp.cpp)

## Linux 编译

在连接机械臂的 Ubuntu 控制机上使用支持 C++20 的编译器和 CMake 3.16 以上版本。libfranka 沿用原 FATROP 工程能连接该机械臂的版本。Crocoddyl 和 Pinocchio 使用同一安装前缀中的兼容版本。[FCI 版本兼容表](https://frankarobotics.github.io/docs/compatibility.html)

若尚未安装 Crocoddyl，可使用 conda-forge 的预编译包。[Crocoddyl 安装说明](https://pypi.org/project/crocoddyl/3.2.1/#installation)

```bash
conda create -n franka_ddp_fci -c conda-forge 'crocoddyl=3.2.1' eigen
conda activate franka_ddp_fci
```

在本工程根目录编译。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$CONDA_PREFIX"
cmake --build build -j2
./build/franka_mpc --help
```

若沿用原工程的 `franka_ddp_nmpc` 环境，并已把匹配的 Crocoddyl 装到同一 `cmeel.prefix`，将上面的 `CMAKE_PREFIX_PATH` 换成 `$CONDA_PREFIX/lib/python3.10/site-packages/cmeel.prefix`。libfranka 安装在自定义路径时，另给 CMake 传 `-DFranka_DIR=/实际路径/lib/cmake/Franka`，该目录应包含 `FrankaConfig.cmake`。

## 实机运行

机器人 IP `172.16.0.2` 在 `src/main.cpp` 的 `kRobotIp` 中设置。直接运行会使用工程内的 `Traj_in/circle_R200_joint_poses_Franka_V100.txt`，并在连接后执行 MoveJ。

```bash
./build/franka_mpc
```

需要更换轨迹时可运行 `./build/franka_mpc 其他轨迹.txt`。第二个参数可指定 URDF 路径。

轨迹使用参考工程的空白分隔格式，首行为表头，数据依次为时间、七轴位置和七轴速度。程序启动时用 RNEA 预计算力矩初值，采用参考工程的碰撞与阻抗设置，以 `0.1` 速度因子执行 MoveJ 到轨迹起点，再进入力矩控制。后台线程运行 DDP，FCI 回调发送最新力矩并开启 libfranka 力矩变化率限制。指令从状态采样起达到 `100 ms` 或后台求解失败时终止控制。[libfranka 力矩控制接口](https://frankarobotics.github.io/libfranka/latest/classfranka_1_1Robot.html)

## 输出文件

实测关节位置和速度写入 `Traj_out/*_actual.txt`。每轮 MPC 的计时写入 `Time_out/*_timing.txt`，故障记录也写入 `Time_out`。

| 计时列 | 统计范围 |
| --- | --- |
| `mpc_solve_ms` | 整次 `MpcSolver::solve`，包含问题创建、前向积分、DDP 和约束检查 |
| `ddp_solve_ms` | Crocoddyl `SolverDDP::solve` 在各轮增广拉格朗日迭代中的累计耗时 |
| `rollout_total_ms` | 整条轨迹前向积分耗时，等于显式积分 `explicit_rollout_ms` 与 DDP 线搜索前向积分 `ddp_forward_pass_ms` 之和，包含未接受的试探步 |
| `integration_step_ms` | 所有阶段的 ABA 和欧拉积分累计耗时，包括求解器单独评估动力学的调用 |
| `dynamics_jacobian_ms`、`constraint_jacobian_ms` | 动力学雅可比计算和约束雅可比装配 |
| `cost_gradient_ms`、`cost_hessian_ms` | 阶段和终端代价的梯度与 Hessian，包含阶段增广拉格朗日项 |
| `ddp_backward_pass_ms` | Crocoddyl 反向递推及其矩阵运算 |

对应的 `_calls` 列记录每项调用次数。各列使用墙钟时间，`ddp_solve_ms` 包含 DDP 内部的前向积分、导数计算和反向递推耗时。

## 函数与调用

- `nonlcon` 沿用 MATLAB 的 `(g, geq)` 约定。`g` 是 Panda URDF 给出的七轴正负力矩残差，要求 `g <= 0`。初值和后续状态由 rollout 生成，因此 `geq` 为空。由于 `SolverDDP` 的步长搜索使用目标值，代码将力矩约束通过增广拉格朗日加入阶段目标，并在返回前检查整条力矩序列。
- `cost_ffun` 沿用 MATLAB 将目标函数独立定义的方式，使用 Franka 参考工程的关节位置、速度跟踪代价以及 `1e-4` 的力矩变化权重。终端只计算跟踪代价。
- `ControlDynamics` 用 Pinocchio ABA 预测状态，并提供动力学雅可比。预测模型采用参考工程的 FCI 重力补偿约定。
- `MpcSolver::solve(time, measured, previous_torque, reference)` 输入测量时间、`[q, dq]`、上次力矩和 `80 × 14` 参考窗口，每行依次是七轴位置和七轴速度。时域为 `0.15 s`，返回当前周期的七轴力矩。`result()` 提供预测状态、力矩、原始代价、约束残差和收敛状态。达到迭代上限时，可行计划的 `converged` 为 `false`。含越界力矩的计划会触发异常。

源码在 `src`，头文件在 `include`，Panda 模型在 `urdf`。MoveJ 辅助代码来自参考工程携带的 libfranka 0.9.2 示例，许可证位于 `third_party/libfranka_examples`。
