# Franka 单重打靶MPC：使用DDP求解器

使用单重打靶法实现MPC控制器，使用Crocoddyl的DDP求解器，[Crocoddyl 3.2.1 DDP 源码](https://github.com/loco-3d/crocoddyl/blob/v3.2.1/src/core/solvers/ddp.cpp)，使用Pinocchio计算ABA，使用显式欧拉积分预测

初始定义2s预测时域，分为81个节点，也就是时间节点为80，一次预测2ms

力矩初始猜测使用RNEA计算，方便优化器计算

## 代码概述

待补充

## 实验

### 1 增加预测时域的节点

#### 2s预测时域 41节点

<div align="center">
    <img src="fig\2_41_position_tracking.png">
    <br>
</div>

<div align="center">
    <img src="fig\2_41_position_error.png">
    <br>
</div>

#### 2s预测时域 81节点

<div align="center">
    <img src="fig\2_81_position_tracking.png">
    <br>
</div>

<div align="center">
    <img src="fig\2_81_position_error.png">
    <br>
</div>

#### 2s预测时域 101节点

<div align="center">
    <img src="fig\2_101_position_tracking.png">
    <br>
</div>

<div align="center">
    <img src="fig\2_101_position_error.png">
    <br>
</div>

### 2 动力学有无摩擦

<div align="center">
    <img src="fig/2_81_position_tracking.png" alt="81 节点不加摩擦的位置跟踪">
    <br>
</div>

<div align="center">
    <img src="fig/2_81_position_error.png" alt="81 节点不加摩擦的位置误差">
    <br>
</div>

<div align="center">
    <img src="fig/2_101_position_tracking.png" alt="101 节点不加摩擦的位置跟踪">
    <br>
</div>

<div align="center">
    <img src="fig/2_101_position_error.png" alt="101 节点不加摩擦的位置误差">
    <br>
</div>

#### 动力学加入摩擦

<div align="center">
    <img src="fig/2_81_add_fic_position_tracking.png" alt="81 节点加入摩擦的位置跟踪">
    <br>
</div>

<div align="center">
    <img src="fig/2_81_add_fic_position_error.png" alt="81 节点加入摩擦的位置误差">
    <br>
</div>

<div align="center">
    <img src="fig/2_101_add_fic_position_tracking.png" alt="101 节点加入摩擦的位置跟踪">
    <br>
</div>

<div align="center">
    <img src="fig/2_101_add_fic_position_error.png" alt="101 节点加入摩擦的位置误差">
    <br>
</div>

### 3 积分方法更换

#### 41节点单重打靶

#### 显式欧拉

<div align="center">
    <img src="fig\2_41_position_error.png">
    <br>
</div>

<div align="center">
    <img src="fig\2_41_position_tracking.png">
    <br>
</div>

#### RK4

<div align="center">
    <img src="fig\2_41_RK4_position_error.png">
    <br>
</div>

<div align="center">
    <img src="fig\2_41_RK4_position_tracking.png">
    <br>
</div>

#### 81节点单重打靶

#### 显式欧拉

<div align="center">
    <img src="fig\2_81_position_error.png">
    <br>
</div>

<div align="center">
    <img src="fig\2_81_position_tracking.png">
    <br>
</div>

#### RK4

<div align="center">
    <img src="fig\2_81_RK4_position_error.png">
    <br>
</div>

<div align="center">
    <img src="fig\2_81_RK4_position_tracking.png">
    <br>
</div>

