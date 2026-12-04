# BuffMPC 仿真调试数据说明

本文面向需要分析 BuffMPC 仿真发散问题的同事，说明我们加了什么数据、怎么录、怎么转 CSV、怎么用 RViz / PlotJuggler / MATLAB 看。

## 1. 背景

`uav_mpc` 原有 ACADO 后端，现新增 FasterMPC（BuffMPC）后端，开关在 `run_control.launch`：

```xml
<param name="mpc_backend" type="string" value="buffmpc"/>
```

BuffMPC 在仿真中会发散，需要回放并分析每一步的求解输入/输出。因此在该后端里补充发布了 11 个调试 topic，全部使用**标准消息类型**，不做自定义 msg。

## 2. 新增的调试 topic

前缀统一为 `/mpc_debug/buff/`，**只在真正调用求解器的那一拍发布**（约 50 Hz）。因此所有 topic 的行数、行序严格一致，CSV 里第 k 行就是第 k 个求解步。

| Topic | 类型 | 数据长度 | 内容 |
| --- | --- | --- | --- |
| `meta` | Float64MultiArray | 8 | `seq, odom_stamp, solve_stamp, due, scp_iter, scp_time, solve_hz, finite` |
| `x0` | Float64MultiArray | 12 | 平坦状态 `[px,py,pz,psi,vx,vy,vz,psidot,ax,ay,az,psiddot]` |
| `flat_ref` | Float64MultiArray | 212 | `dt, ns` + 21 个参考点，每点 `[p3,v3,a3,yaw]` |
| `x_ref` | Float64MultiArray | 132 | 求解器输入的状态窗口 12×11（列主序） |
| `u_ref` | Float64MultiArray | 40 | 求解器输入的输入窗口 4×10（列主序） |
| `state_seq` | Float64MultiArray | 132 | 求解器输出的状态序列 12×11 |
| `input_seq` | Float64MultiArray | 40 | 求解器输出的输入序列 4×10 |
| `control` | Float64MultiArray | 12 | `a_pred(3), u0(4), F, wx, wy, wz, ok` |
| `pred_path` | nav_msgs/Path | 11 pose | `state_seq` 的位置 + 偏航，RViz 用 |
| `ref_path` | nav_msgs/Path | 11 pose | `x_ref` 的位置 + 偏航，RViz 用 |
| `flat_ref_path` | nav_msgs/Path | 21 pose | FSM 下发的原始参考，RViz 用 |

补充说明：

- `F/wx/wy/wz` 是 `computeFlatControl()` 最终输出的 `[推力, 机体角速度]`，`ok=false` 表示推力向量退化（接近 0）。
- `finite` 为 0 表示 `x0/state_seq/input_seq/control` 里出现了 NaN 或 Inf。
- `x_ref` 第 1 列被实测状态覆盖，最后一列是终端目标。
- 保持不变的老 topic：`/odom`、`/mpc_ref_traj`、`/mpc_debug/raw_control`（100 Hz 实际下发控制）、`/mpc_debug/mode` 等。
- `/mpc_debug/acado_*` 仍会照常录，但 buffmpc 模式下没有数据。

## 3. 录制 bag

```bash
source /opt/ros/noetic/setup.bash
roslaunch uav_mpc run_control.launch

# 另开终端
bash src/quadrotor_mpc_-main/rosbag_record.sh ~/rosbags/quadrotor_mpc buff_debug
# Ctrl+C 结束
```

- 默认 `--lz4` 压缩，回放/读取时透明解压，无需手动处理。
- 输出：`~/rosbags/quadrotor_mpc/buff_debug_<时间戳>.bag`
- 临时关闭调试发布：`rosparam set /mpc_node/buffmpc/debug false`

## 4. 转 CSV

```bash
bash src/quadrotor_mpc_-main/bag_to_csv.sh ~/rosbags/quadrotor_mpc/buff_debug_xxx.bag
```

- 默认输出到同名的 `_csv/` 目录，一个 topic 一个 CSV。
- 脚本末尾会检查所有 `buff/*` 的行数是否一致；不一致通常说明 bag 中途开始/结束。
- 转换基于 `rostopic echo -b -p`，**不需要 roscore**。

CSV 列结构（`Float64MultiArray`）：

```
time_ns, layout.data_offset, data0, data1, ... dataN
```

- `time_ns`：bag 记录时间（纳秒）。`Float64MultiArray` 没有 header，所以不是精确求解时刻；要精确时间用 `meta` 的两个时间戳。
- `layout.data_offset`：恒为 0，可忽略。
- 数据从第 3 列开始。`nav_msgs/Path` 的 CSV 会展开成 `poses0.pose.position.x` 这类列，`time_ns` 取的是 `header.stamp`（即 odom 时间戳）。

MATLAB 读取示例：

```matlab
M = readmatrix('mpc_debug_buff_x_ref.csv');
T = M(:,1) * 1e-9;            % time_ns -> s
X = M(:,3:end);               % 跳过 time_ns 与 layout.data_offset
xr = reshape(X(k,:), 12, 11); % 第 k 步的 12x11 参考窗口（列主序）

M = readmatrix('mpc_debug_buff_meta.csv');
seq      = M(:,3);            % data0
scp_iter = M(:,7);            % data4
scp_time = M(:,8);            % data5
finite   = M(:,10);           % data7
```

## 5. RViz 回放

```bash
roscore

# 路径 frame_id 是 world，rviz 固定帧是 map，需要这条静态变换
rosrun tf2_ros static_transform_publisher 0 0 0 0 0 0 world map

rviz -d src/quadrotor_mpc_-main/bag_anal_v0.rviz

rosbag play --pause ~/rosbags/quadrotor_mpc/buff_debug_xxx.bag
```

- `--pause` 后按空格开始；慢放用 `-r 0.2`。
- 三条新轨迹：`buff_pred_path`（青色，预测）、`buff_ref_path`（橙色，求解参考窗口）、`buff_flat_ref_path`（黄色，FSM 原始目标）。
- 原有 `pred_path/ref_path` 是 ACADO 专用，buffmpc 下为空，可取消勾选。

## 6. PlotJuggler 查看

```bash
sudo apt install ros-noetic-plotjuggler ros-noetic-plotjuggler-ros
rosrun plotjuggler plotjuggler
```

- Data Source 选 **ROS Bag**，打开 `.bag`。
- 展开 `/mpc_debug/buff/x_ref/data` 这类向量，多选后右键加入曲线。
- 导出：工具栏 **Export** → CSV。

## 7. 建议的排查顺序

1. `meta.data7`（finite）：先确认解有没有 NaN/Inf，出现在第几步。
2. `meta.data4/5`（scp_iter / scp_time）：是否经常打满或耗时突增。
3. `control.data8`（F）：是否贴着 2 或 12（推力上下界）跑；`control.data11`（ok）是否出现 0。
4. `x0.data2`（实测高度）与 `state_seq` 第 3 个分量（预测高度）对比：预测是否迅速飞掉。
5. `x_ref`：第 1 列应等于 `x0`，最后一列应是终端目标；若最后一列异常，问题在 `buildWindow` 的参考构造。
6. `u_ref` / `input_seq`：jerk 是否撞 ±50 边界。

一个已知疑点：当前 `buffmpc_backend.cpp` 里求解参数是 `SCP_Max=3`、`ADMM_Max=5`，而 FasterMPC 仓库中验证通过（跟踪误差 5 cm）的配置是 `SCP_Max=10`、`ADMM_Max=500`。ADMM 上限被大幅削减，建议优先核对这一点。

## 8. 文件位置

| 文件 | 作用 |
| --- | --- |
| `quadrotor_mpc/src/buffmpc_backend.cpp` | 调试 topic 发布 |
| `quadrotor_mpc/include/uav_mpc/buffmpc_backend.h` | 接口声明 |
| `rosbag_record.sh` | 录制脚本（含 buff topic、lz4） |
| `bag_to_csv.sh` | bag → CSV |
| `bag_anal_v0.rviz` | RViz 配置 |
