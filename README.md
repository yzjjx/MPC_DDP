# Franka 单重打靶MPC：使用DDP求解器

使用单重打靶法实现MPC控制器，使用Crocoddyl的DDP求解器，[Crocoddyl 3.2.1 DDP 源码](https://github.com/loco-3d/crocoddyl/blob/v3.2.1/src/core/solvers/ddp.cpp)，使用Pinocchio计算ABA，采用经典四阶 Runge–Kutta（RK4）积分预测

初始定义2s预测时域，分为81个节点，也就是时间节点为80，一次预测2ms

力矩初始猜测使用RNEA计算，方便优化器计算

## 代码概述

待补充

## 实验

### 1 增加预测时域的节点

#### 2s预测时域 41节点

#### 2s预测时域 81节点

#### 2s预测时域 101节点

### 2 动力学加入摩擦

#### 动力学不加摩擦

#### 动力学加入摩擦

### 3 积分方法更换

#### 显式欧拉

#### 隐式欧拉

#### 梯形法

#### RK4
