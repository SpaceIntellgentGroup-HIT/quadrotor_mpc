#!/usr/bin/env bash
set -euo pipefail

BAG_DIR="${1:-$HOME/rosbags/quadrotor_mpc}"
TAG="${2:-buff_debug}"
STAMP="$(date +%Y%m%d_%H%M%S)"
BAG_FILE="${BAG_DIR}/${TAG}_${STAMP}.bag"

# 通用链路 topic（仿真/真机均适用）
TOPICS=(
  /vrpn_client_node/NMPC0/pose
  /odom
  /mpc_ref_traj
  /mavros/state
  /mavros/setpoint_raw/attitude
  /mavros/local_position/pose
  /mavros/local_position/odom
  /mavros/local_position/velocity_local
  /mavros/imu/data
  /mavros/battery
  /mpc_debug/mode
  /mpc_debug/ref_pose
  /mpc_debug/raw_control
  /mpc_debug/hover_thrust
  # 仅 ACADO 后端会发布（buffmpc 模式下无数据，保留以兼容）
  /mpc_debug/acado_pred_path
  /mpc_debug/acado_ref_path
  /mpc_debug/acado_pred_u
  /mpc_debug/acado_x0
)

# buffmpc 后端特有调试 topic（方案 A）
#   全部为标准消息，可用 bag_to_csv.sh 或
#   rostopic echo -b <bag> -p <topic> 离线转成 CSV
BUFF_DEBUG_TOPICS=(
  /mpc_debug/buff/meta
  /mpc_debug/buff/x0
  /mpc_debug/buff/flat_ref
  /mpc_debug/buff/x_ref
  /mpc_debug/buff/u_ref
  /mpc_debug/buff/state_seq
  /mpc_debug/buff/input_seq
  /mpc_debug/buff/control
  /mpc_debug/buff/pred_path
  /mpc_debug/buff/ref_path
  /mpc_debug/buff/flat_ref_path
)

ALL_TOPICS=("${TOPICS[@]}" "${BUFF_DEBUG_TOPICS[@]}")

mkdir -p "${BAG_DIR}"

if ! command -v rosbag >/dev/null 2>&1; then
  echo "[ERROR] 未找到 rosbag，请先 source ROS 环境。"
  exit 1
fi

echo "[INFO] 输出文件: ${BAG_FILE}"
echo "[INFO] 录制以下 topic:"
printf '  - %s\n' "${ALL_TOPICS[@]}"
echo "[INFO] 未发布的 topic 不会报错，只会没有数据（例如 buffmpc 模式下的 acado_*）。"
echo "[INFO] 压缩: --lz4"
echo "[INFO] 按 Ctrl+C 停止录制"
echo "[INFO] 录完后转 CSV: bash bag_to_csv.sh ${BAG_FILE}"
echo "[INFO] 提示：RViz 打开 bag_anal_v0.rviz 可直接显示 pred_path / ref_path / flat_ref_path。"

rosbag record --lz4 --tcpnodelay -O "${BAG_FILE}" "${ALL_TOPICS[@]}"
