# my_two_wheel Webots-Simulink 联合仿真工程说明

本工程是一个两轮自平衡/双轮转向机器人在 Webots 中建模，并与 MATLAB/Simulink 联合仿真的案例。工程中包含两种联仿方式：

1. `controllers/controller_for_twrb`：MATLAB controller + Simulink 同步联合仿真，是本工程的主要方式。
2. `controllers/my_controller_py`：Python Webots controller + UDP + Simulink 的异步通信方案。

## 启动流程
在webots中进入world文件，其余要求按“两轮车开发大纲”配置后，在机器人node下选择控制器为`controllers/controller_for_twrb`或者`controllers/my_controller_py`
点击运行即可，随后自动打开simulink，运行simulink即可
## 目录结构

```text
my_two_wheel/
├─ FinalTwoWheel.proto
├─ controllers/
│  ├─ controller_for_twrb/
│  │  ├─ controller_for_twrb.m
│  │  ├─ lqr_and_initial.m
│  │  ├─ twowheel.slx
│  │  ├─ controller/
│  │  │  ├─ DisturbanceObserver.m
│  │  │  └─ NMPC_for/
│  │  ├─ function/
│  │  │  ├─ dynamic/
│  │  │  └─ *.m
│  │  └─ slprj/
│  └─ my_controller_py/
│     ├─ my_controller_py.py
│     └─ twowheel_webots_bridge.slx
├─ libraries/
├─ plugins/
├─ protos/
│  ├─ FinalTwoWheel.proto
│  ├─ final_two_wheel.urdf
│  ├─ final_two_wheel.csv
│  └─ meshes/
└─ worlds/
   └─ two_wheel_rb.wbt
```

## 主工程目录作用

### `worlds`

`worlds/two_wheel_rb.wbt` 是 Webots 世界文件。当前世界中直接实例化了一个名为 `FinalTwoWheel` 的 `Robot`，并设置：

- `WorldInfo.basicTimeStep = 5`，对应 5 ms 仿真基本步长。
- 地面为 `RectangleArena`，摩擦参数 `coulombFriction = 0.8`。
- 机器人 controller 设置为 `controller "controller_for_twrb"`，因此打开世界后 Webots 会启动同步联仿 controller。
- 机器人上包含 `imu`、`gps`、`dimu`、`acc` 等传感器，以及前/后转向、前/后轮、陀螺进动和自转相关电机/传感器。

### `protos`

`protos/FinalTwoWheel.proto` 是从 `protos/final_two_wheel.urdf` 导出的 Webots PROTO 机器人模型，定义了 `base_link`、前叉、前转向、前轮、后叉、后转向、后轮、陀螺外框和转子等刚体、关节、质量、质心和惯量。

`protos/meshes` 存放机器人各部件的 STL 网格，例如 `base_link.STL`、`front_wheel.STL`、`rear_wheel.STL`、`zhuanzi.STL` 等。

`protos/final_two_wheel.csv` 保存了从 CAD/URDF 导出时的质量、惯量、关节、网格和坐标系信息，可作为核对 PROTO 参数的源数据。

根目录下的 `FinalTwoWheel.proto` 与 `protos/FinalTwoWheel.proto` 内容相近，但路径写法不同：根目录版本使用相对网格路径，`protos` 内版本和当前 `.wbt` 中多处使用了 `E:/WORK/webot/my_two_wheel/...` 形式的绝对路径。迁移工程时需要重点检查这些硬编码路径。

### `controllers`

`controllers` 下包含两套 Webots controller：

- `controller_for_twrb`：MATLAB controller，同步推进 Webots 与 Simulink。
- `my_controller_py`：Python controller，通过 UDP 与 Simulink 交换数据。

### `libraries` 与 `plugins`

当前 `libraries` 目录为空。`plugins` 下有 `physics`、`remote_controls`、`robot_windows` 三个目录，但当前没有实际插件文件，可视为 Webots 工程标准预留目录。

## 主要方案：`controller_for_twrb` 同步联合仿真

### 启动链路

Webots 打开 `worlds/two_wheel_rb.wbt` 后，因为机器人 controller 为 `controller_for_twrb`，会执行：

```text
controllers/controller_for_twrb/controller_for_twrb.m
```

该脚本完成以下工作：

1. 调用 `desktop;` 打开 MATLAB 桌面。
2. 调用 `[rb_params,s_desire,Klqr1,Klqr2]=lqr_and_initial();` 初始化整车参数、期望状态、LQR 增益和观测器表。
3. `addpath` 加入 `controller/NMPC_for` 和 `function/dynamic` 等路径。
4. 加载 `L_lookup.mat`。
5. 设置 `TIME_STEP = 5`，与 Webots 世界的 `basicTimeStep = 5` 对齐。
6. 通过 `wb_robot_get_device` 获取 Webots 设备句柄：
   - 电机：`front_steer_revolute`、`rear_steer_revolute`、`front_wheel_rotation`、`rear_wheel_rotation`
   - 传感器：`acc`、`dimu`、`gps`、`imu`
   - 位置传感器：前/后转向、前/后轮旋转位置传感器
7. 通过 `wb_*_enable` 启用传感器。
8. `open_system('twowheel'); load_system('twowheel');` 打开并加载 Simulink 模型 `twowheel.slx`。
9. 这里获得句柄在`simulink`中以`constant`模块传入`matlab function`

注意：`controller_for_twrb.m` 中的 `addpath` 使用了 `E:\WORK\webot\my_two_wheel\...` 绝对路径。如果工程目录移动，需要改成当前工程路径或相对路径。

### `twowheel.slx` 顶层结构

从 `.slx` 内部结构读取到，`twowheel.slx` 顶层主要包含：

- `Subsystem`：生成期望状态、手柄/开关命令和模式索引。
- `controller`：控制器主体，输入当前状态、期望状态、模式索引和命令，输出电机控制量。
- `webot_connection`：同步推进 Webots，采集 Webots 传感器并把控制量写回 Webots。
- `Memory`、`Goto/From state`：保存并回传上一拍/当前状态。
- `omega`、`prec`、`rs`、`stop` 等 RockerSwitch，以及 `Slider`：用于手动切换控制功能或调试参数。

顶层数据流可概括为：

```text
Webots 传感器/电机状态
        ↑
        │
webot_connection ── state ──> controller ── motor command ──> webot_connection
        ↑                         ↑
        │                         │
        └──── Subsystem 生成的期望状态、模式索引、开关命令
```

### `webot_connection`：采集 Webots 与回写 Webots 的核心

`webot_connection/MATLAB Function` 的函数名为：

```matlab
function [acc,eluer_angle,deluer_angle,position,motor_position] = ...
    simulink_connect_webots(T,motor,sensor,motor_sens,motor_in,motor_position_set,cmd)
```

这是同步联仿中最关键的桥接函数。

#### 1. 同步推进 Webots

函数内部调用：

```matlab
wb_robot_step(T)
```

这意味着 Simulink 每执行一次该 MATLAB Function，就让 Webots 按 `T` 前进一步。当前 `T` 来自 `TIME_STEP`，即 5 ms。

#### 2. 采集 Webots 数据

函数从 Webots 读取：

- 加速度：`wb_accelerometer_get_values(acc_tag)`
- 姿态角：`wb_inertial_unit_get_roll_pitch_yaw(imu_tag)`
- 角速度：`wb_gyro_get_values(gyro_tag)`
- 位置：`wb_gps_get_values(gps_tag)`
- 前/后转向角：`wb_position_sensor_get_value(f_steer_p_tag)`、`wb_position_sensor_get_value(r_steer_p_tag)`
- 前/后轮角位置：`wb_position_sensor_get_value(f_drive_p_tag)`、`wb_position_sensor_get_value(r_drive_p_tag)`
- 电机当前速度：`wb_motor_get_velocity(...)`

输出信号随后被 `Demux` 和 `BusCreator` 整理成状态总线，典型状态包括：

- `phi`、`theta`、`psi`
- `dphi`、`dtheta`、`dpsi`
- `x`、`y`、`z`
- `delta_f`、`ddelta_f`
- `delta_r`、`ddelta_r`
- `fd_theta`、`fd_w`
- `rd_theta`、`rd_w`

#### 3. 把控制信息返回给 Webots

函数从 `controller` 输入的 `motor_in` 中解包：

- `f_steer_v`
- `r_steer_v`
- `f_drive_v`
- `r_drive_v`

并向 Webots 写入：

```matlab
wb_motor_set_position(f_steer_motor,motor_position_set(1));
wb_motor_set_position(r_steer_motor,motor_position_set(2));
wb_motor_set_position(f_drive_motor,inf);
wb_motor_set_position(r_drive_motor,inf);

wb_motor_set_velocity(f_steer_motor,f_steer_v);
wb_motor_set_velocity(r_steer_motor,r_steer_v);
wb_motor_set_torque(f_drive_motor,f_drive_v);
```

后轮驱动根据 `cmd_stop = cmd(5)` 切换控制方式：

```matlab
if cmd_stop==0
    wb_motor_set_velocity(r_drive_motor,r_drive_v);
else
    wb_motor_set_torque(r_drive_motor,r_drive_v);
end
```

因此，这个 MATLAB Function 同时承担了“采集 Webots”和“向 Webots 回写控制”的职责，也是同步联仿闭环的实际接口。

注意：从 `.slx` 结构中看到 `webot_connection` 里 `motor_sens` 的常量包含 `front_steer_p_sens`、`rear_steer_p_sens`、`front_drive_p_sens`，但另一个轮速传感器常量疑似也写成了 `front_drive_p_sens`，需要在 Simulink 图中确认是否应为 `rear_drive_p_sens`。

### `Subsystem`：期望量和模式命令

`Subsystem/MATLAB Function4` 的函数为：

```matlab
handle_cmd(ch,s_des,cmd_dash)
```

主要作用：

- 将遥控通道 `ch` 映射为前后转向、前后驱动速度/力矩指令。
- 输出 `drive_cmd`、`prec_cmd`、`omega_cmd`、`rs_cmd`、`stop_cmd` 等开关量。
- 根据 `ch(7)` 和 `ch(5)` 的组合设置模式：
  - 默认关停/复位
  - 双轮转向
  - 单轮转向
  - 定车
  - 固定车速模式等
- 当 `index_handle == 0` 时，不使用手柄输入，而改用 `s_des` 中的期望状态。

该子系统中还包含 `CAN Configuration` 和 `CAN Receive`，采样时间为 `0.01`，用于从 CAN/虚拟 CAN 获取遥控器或外部指令。

### `controller`：控制器主体

`controller` 子系统内包含多类控制模块：

- `lqr1`：基于速度查表的 LQR 平衡控制。
- `smc_fb`：滑模控制与陀螺辅助控制。
- `驱动`：驱动控制、参考生成和部分 MPC/NMPC 逻辑。
- `alter_force`：辅助/替代控制量生成。
- `controller_select`：在不同控制器输出之间选择。
- `MATLAB Function`：根据开关命令对最终控制量进行屏蔽或切换。

`controller/MATLAB Function` 中的 `model_choose(v, alter_force, u, cmd)` 会根据命令开关处理最终输出：

- `driver_sw == 0` 时关闭前后驱动。
- `prec_sw == 0` 时关闭陀螺进动输出。
- `rs_sw == 0` 时后转向使用 `alter_force(2)`。
- `stop_sw == 1` 时后轮驱动置零，前转向使用 `alter_force(1)`。
- 最终输出 `U=[fs_t;fd_t;rs_t;rd_t;prec_t]`。

## 控制和初始化相关文件

### `lqr_and_initial.m`

该文件是同步仿真启动时的重要初始化函数，输出：

```matlab
[rb_params,s_desire,Klqr1,Klqr2]
```

主要工作：

- 调用 `init_rb_params()` 生成整车参数。
- 调用 `state_init()` 生成期望状态。
- 在速度网格上离线计算两套 LQR 增益：
  - 低速使用 `Klqr1`
  - 较高速使用 `Klqr2`
- 计算增广扰动观测器增益 `L_table`，并保存到 `L_lookup.mat`。
- 速度网格中代码使用 `v_rx=0.01*i`，生成约 0.01 到 10 m/s 的查表范围。

### `function/init_rb_params.m`

集中定义两轮机器人参数，包括：

- 质量：`M`、`M_b`、`M_gs`、`M_w`、`M_fork`
- 几何：`l_g`、`h_g`、`l`、`R_1`、`R_gs`、`h_gs`、`l_t`、`eta`
- 惯量：`J_bxx`、`J_byy`、`J_bzz`、`J_fkxx`、`J_fkyy`、`J_fkzz`、`J_fyy`、`J_cx`、`J_cz` 等
- 陀螺转速：`Omega=628 rad/s`
- 最大转向角速度：`ddelta_max=deg2rad(120)`

### `function/state_init.m` 与 `function/state_des.m`

`state_init.m` 返回结构体形式的初始期望值：

- `phi`
- `dphi`
- `delta_f`
- `ddelta_f`
- `delta_r`
- `ddelta_r`
- `gamma`
- `dgamma`
- `fd_w`
- `rd_w`

`state_des.m` 是手动设置期望值的脚本式函数，当前设置了侧倾、前后转角、进动角和后轮角速度等变量，但没有返回值，更像早期调试脚本。

### `controller/DisturbanceObserver.m`

这是一个 `matlab.System` 类，设计为 Simulink 可用的神经网络扰动观测器：

- 输入：状态 `x`、控制 `u`、残差 `residual`、学习使能 `learn_enable`
- 输出：三维扰动估计 `dist_est`
- 内部网络为 `featureInputLayer(10) -> FC(20) -> ReLU -> FC(15) -> ReLU -> FC(3)`
- 支持在线学习，但当前实现中 `dlgradient` 的使用可能需要在 MATLAB 中进一步验证。

## Simulink 控制模块中的主要 MATLAB Function

以下函数位于 `twowheel.slx` 的 Stateflow/MATLAB Function 块中：

### LQR 控制

`controller/lqr1/MATLAB Function`：

```matlab
function [k,index] = fcn(v_rx, Klqr2, Klqr1)
```

根据速度选择 `Klqr1` 或 `Klqr2`，并从查表结构中取出 2x4 的反馈增益 `k`。

`controller/lqr1/MATLAB Function2`：

```matlab
function [u ,u_comp,u_ss]= fcn(k,X,X_des,u_prev,v_rx,L,rb_params)
```

主要计算：

- LQR 状态反馈 `-k*(X-X_des)`
- 扰动观测器/ESO 补偿 `u_comp`
- 稳态补偿 `u_ss`

### SMC 与陀螺辅助

`controller/smc_fb/MATLAB Function`：

```matlab
function [delta_ref, s] = smc_roll_controller(phi, dphi,delta_des,s_desire)
```

使用滑模面：

```matlab
s = dphi + lambda*(phi-s_desire.phi)
```

并输出前后轮反向的转向补偿。

`controller/smc_fb/MATLAB Function1`：

```matlab
function [u, v] = main_controller_fb_line_smc(...)
```

实现前后转向与陀螺进动相关的反馈线性化/PD 控制，输出控制力矩。

`controller/smc_fb/MATLAB Function2`：

```matlab
function gamma_ref = gyro_assist(phi, dphi, s_desire)
```

根据侧倾角和侧倾角速度生成陀螺进动角参考，并限幅在 `±pi/18`。

### 路径与状态估计

`controller/Subsystem/MATLAB Function`：

```matlab
function [x_est, y_est, psi_used] = dr_estimator_reset(vx, delta_f, psi_meas, reset_flag)
```

基于自行车模型进行航迹推算，支持用 IMU 航向作为初始偏置重置位置。

`controller/Subsystem/MATLAB Function1`：

```matlab
nearest_point_local(x, y, psi, path_id, traj)
```

在圆形、S 弯、8 字轨迹中搜索最近点，输出横向误差 `e_y` 和航向误差 `e_psi`。

### 驱动与 MPC/NMPC

`controller/驱动/MATLAB Function`：

```matlab
generate_reference(command, prev_x_ref, transition_time)
```

生成前轮转角参考，并做平滑过渡。

`controller/驱动/Subsystem/MATLAB Function`：

```matlab
bike_mpc_controller(x_current, x_ref, rb_params)
```

使用 `fmincon` 做在线 MPC 求解，预测时域 `Np=15`，控制时域 `Nc=10`。

`controller/NMPC_for` 中还有基于 CasADi 的 NMPC：

- `build_nmpc_solver.m`：构建并保存 `nmpc_solver.casadi` 和 `nmpc_params.mat`。
- `nmpc_sfunc.m`：Level-2 MATLAB S-Function，加载 `nmpc_solver.casadi`，输入 4 维状态，输出 1 维控制量。
- `nmpc_traj_sfunc.m`：加载 `nmpc_traj.casadi`，输入 6 维状态、6 维参考和 2 维参数，输出 2 维控制量。
- `nmpc_solver_traj.m`、`nmpc_solver_two_wheel.m`、`nmpc_solver_variable.m`：不同状态维度/模型形式的求解器生成脚本。

## 动力学与轨迹函数

### `function/dynamic`

该目录包含用于 MPC/NMPC 和模型预测的动力学积分函数：

- `bike_dynamic_rk4.m`：返回结构体形式的 RK4 积分器与两轮动力学函数，供 CasADi 构建求解器使用。
- `rk4_integrator_unified.m`：统一 RK4 积分器，支持 `fixed` 4 维模型和 `variable` 6 维模型。
- `rk4_dynamic_two_stop.m`：双轮/定车相关动力学积分。
- `RK4_dynamic_traj.m`：轨迹跟踪相关动力学积分。
- `dynamic_for_lamba.m`：较完整的动力学表达式文件，可能用于符号推导或控制器参数计算。

`rk4_integrator_unified.m` 的状态含义：

- `fixed`：`[phi; phi_dot; theta_f; theta_f_dot]`，前轮转角固定为 `pi/4`。
- `variable`：`[phi; phi_dot; theta_f; theta_f_dot; delta_f; delta_f_dot]`，控制输入包括轮驱动/转向相关力矩。

### `function/generate_trajectories.m`

生成离线轨迹并保存到 `trajectory_fixed.mat`：

- 圆形轨迹：半径 3 m。
- S 弯轨迹：由半径 5 m 的圆弧和直线拼接。
- 8 字轨迹：两个半径 3 m 的圆环拼接。

`plot_trajectories.m` 用于加载 `trajectory_fixed.mat` 并可视化这些轨迹。

## 轮胎点云与轮胎模型

### 点云生成

`function/generateEllipticalTirePoints.m`：

- 生成椭圆截面的摩托车轮胎点云。
- 输入轮胎半径、宽度、椭圆半轴和采样点数。
- 输出 `3 x N` 点云。

`function/generateMotorcycleTirePoints.m`：

- 函数名为 `generateRealisticTirePoints`。
- 根据胎冠半径、胎侧半径生成更接近真实轮胎截面的点云。

`function/enhanceContactZone.m`：

- 在可能接触地面的区域增加中间点，提高接触区点密度。

`function/addTireTreadPattern.m`：

- 在外层轮胎点上叠加正弦形式花纹扰动。

`function/visual_point.m`：

- 使用 `scatter3` 和半透明圆柱辅助显示轮胎点云。

### 简化轮胎模型

`function/tire_model.m` 返回一个包含函数句柄的结构体：

- `stiffness`：根据胎压估算接触刚度。
- `deformed_points`：根据垂向载荷和胎压计算点云形变。
- `fx_fy`：简化 Magic Formula 计算纵向力和侧向力。

注意：`applyTireDeformation` 内部使用了变量 `R`，但函数输入中没有传入 `R`，当前代码直接运行可能需要补充轮胎半径参数或改为从点云估计半径。

## 第二方案：`my_controller_py` UDP 异步联合仿真

`controllers/my_controller_py/my_controller_py.py` 是 Python Webots controller，核心思路是 Webots 和 Simulink 不通过 `wb_robot_step` 同步锁步，而是通过 UDP 包异步交换数据。

### Python 侧

Python controller：

- 启用 `imu`。
- 获取 `front_wheel_rotation` 和 `rear_wheel_rotation` 两个轮电机。
- 将轮电机设置为速度控制模式：

```python
mF.setPosition(float('inf'))
mR.setPosition(float('inf'))
```

每个 Webots step 中：

1. 读取 `imu.getRollPitchYaw()` 和 `robot.getTime()`。
2. 打包传感器数据发送到 Simulink：

```text
<I d d d d>
seq(uint32), sim_time(double), roll(double), pitch(double), yaw(double)
```

共 36 字节，小端序，目标地址 `127.0.0.1:54000`。

3. 非阻塞接收控制命令：

```text
<I d d>
seq(uint32), v_front(double), v_rear(double)
```

共 20 字节，小端序，监听端口 `54001`。

4. 收到有效控制包后设置前/后轮速度。

### Simulink 侧：`twowheel_webots_bridge.slx`

该模型读取到的顶层结构：

- `UDP Receive`：本地地址 `127.0.0.1`，端口 `54000`，数据大小 `[36,1]`，类型 `uint8`。
- `Byte Unpacking1`：解包为 `uint32,double,double,double,double`。
- `Mux`：将 `sim_time, roll, pitch, yaw` 组成输入。
- `DUT`：Model Reference，引用 `twowheel` 模型。
- `Demux`：将 `DUT` 输出拆成前后轮速度。
- `Byte Packing1`：打包为 `uint32,double,double`。
- `UDP Send`：发送到端口 `54001`。

模型中还保留了两个被注释的 MATLAB Function：

- `mf_unpack_from_webots`：手写小端 UDP 解包函数。
- `mf_pack_to_webots`：手写小端 UDP 打包函数。

这两个函数虽然当前在模型中被注释，但很清楚地说明了异步 UDP 方案的数据格式。

注意：`UDP Send` 中读取到的 Host 为 `127.0.0.2`，而 Python 在 `0.0.0.0:54001` 监听。Windows 下 `127.0.0.2` 通常仍属于 loopback，但如果收不到命令，建议优先确认这里是否需要改成 `127.0.0.1`。

## 二进制/缓存文件说明

- `.slx`：Simulink 模型。本文已通过解包 XML 和 Stateflow 代码读取结构，但不能替代在 MATLAB 图形界面中查看连线布局。
- `.slxc`：Simulink 缓存文件，通常可由 MATLAB/Simulink 重新生成。
- `slprj/`：Simulink/Stateflow 生成代码、缓存和中间文件。
- `.mat`：保存参数、查表、轨迹或求解器参数，例如 `L_lookup.mat`、`trajectory_fixed.mat`、`nmpc_params.mat`。
- `.casadi`：CasADi 序列化求解器，例如 `nmpc_solver.casadi`、`nmpc_traj.casadi`。
- `.mlx`：MATLAB Live Script，当前未完整解析，建议在 MATLAB 中打开补充说明。

## 运行依赖

根据当前代码，至少需要：

- Webots R2023a 最好不要超过这个版本。
- MATLAB + Simulink。
- 设置环境变量
- 与matlab兼容的C编译器 `mingw64，matlab官网下载`
- 打开系统设置，找到系统信息（以win10为例子在windows系统中，找到高级系统设置，在环境变量选项中选择，添加系统变量  WEBOTS_HOME 路径选择，webot的安装路径
- 编辑路径,在系统变量中，找到`Path`变量，点击编辑,输入`%WEBOTS_HOME%\lib\controller`，另其一行输入`%WEBOTS_HOME%\msys64\mingw64\bin`同时保证matlab路径被添加进来`bin/win64`
- MATLAB Webots API ，记得全部添加到路径，以及解释执行。
- Control System Toolbox：`lqr`、`place`。
- Stateflow/Simulink MATLAB Function 支持。
- CasADi：用于 `controller/NMPC_for` 中的 NMPC 求解器。
- Instrument Control Toolbox 或对应 UDP/CAN 支持模块：用于 UDP、CAN Receive/Configuration。
- Optimization Toolbox：用于部分 `fmincon` MPC。
- Deep Learning Toolbox：用于 `DisturbanceObserver.m`。

## 建议补充/确认项

1. 将 `controller_for_twrb.m` 和 `.wbt`/`.proto` 中的绝对路径改为相对路径，便于工程迁移。
2若使用 UDP 异步方案，确认 `UDP Send` 的目标地址 `127.0.0.2` 是否符合本机网络配置。

