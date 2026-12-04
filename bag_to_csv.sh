#!/usr/bin/env bash
# 将 rosbag 中关注的 topic 离线转成 CSV（每个 topic 一个文件）。
#   - 基于 rostopic echo -b -p，不需要 roscore
#   - 数组字段会展开成 data0..dataN / posesK.pose.position.x 等列
#   - 第一列 time_ns 对 Float64MultiArray 是 bag 记录时间；
#     对 nav_msgs/Path 取 header.stamp（本工程已置为 odom 时间戳）
#
# 用法: bash bag_to_csv.sh <bag文件> [输出目录]
#   默认输出目录: <bag文件去掉扩展名>_csv

set -uo pipefail

BAG="${1:-}"
if [[ -z "${BAG}" || ! -f "${BAG}" ]]; then
  echo "用法: $0 <bag文件> [输出目录]"
  exit 1
fi
OUT="${2:-${BAG%.bag}_csv}"

# 未 source 时尝试常见安装路径
if ! command -v rostopic >/dev/null 2>&1; then
  for setup in /opt/ros/noetic/setup.bash /opt/ros/melodic/setup.bash; do
    if [[ -f "${setup}" ]]; then
      # shellcheck disable=SC1090
      source "${setup}"
      break
    fi
  done
fi
if ! command -v rostopic >/dev/null 2>&1; then
  echo "[ERROR] 未找到 rostopic，请先 source ROS 环境。"
  exit 1
fi

TOPICS=(
  /odom
  /mpc_ref_traj
  /mavros/setpoint_raw/attitude
  /mavros/local_position/odom
  /mpc_debug/mode
  /mpc_debug/raw_control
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

mkdir -p "${OUT}"
echo "[INFO] bag   : ${BAG}"
echo "[INFO] 输出  : ${OUT}"

BUFF_ROWS=()
for t in "${TOPICS[@]}"; do
  name="$(printf '%s' "${t}" | sed 's#^/##; s#/#_#g')"
  tmp="${OUT}/${name}.csv"
  # 表头里 rostopic 会加 field. 前缀；%time 改名为 time_ns
  if rostopic echo -b "${BAG}" -p -w 18 "${t}" 2>/dev/null \
      | sed -e '1s/%time/time_ns/' -e '1s/field\.//g' > "${tmp}"; then
    if [[ -s "${tmp}" ]]; then
      rows=$(( $(wc -l < "${tmp}") - 1 ))
      printf '[OK]   %-38s %6d 行 -> %s\n' "${t}" "${rows}" "${tmp}"
      case "${t}" in /mpc_debug/buff/*) BUFF_ROWS+=("${rows}") ;; esac
    else
      rm -f "${tmp}"
      printf '[SKIP] %-38s 无数据\n' "${t}"
    fi
  else
    rm -f "${tmp}"
    printf '[SKIP] %-38s 读取失败/无数据\n' "${t}"
  fi
done

# buff 专用 topic 只应在求解步发布，行数必须完全一致（同一行 = 同一求解步）
if (( ${#BUFF_ROWS[@]} > 1 )); then
  first="${BUFF_ROWS[0]}"
  bad=0
  for r in "${BUFF_ROWS[@]}"; do
    [[ "${r}" != "${first}" ]] && bad=1
  done
  if (( bad )); then
    echo "[WARN] buff topic 行数不一致: ${BUFF_ROWS[*]}"
    echo "       可能原因: bag 中途开始/结束，或某个 topic 发布异常。"
  else
    echo "[OK]   buff topic 行数一致: ${first}（行序即求解步序）"
  fi
fi

cat <<'EOF'

MATLAB 读取示例:
  M = readmatrix('mpc_debug_buff_x_ref.csv');   % 自动跳过表头
  T = M(:,1) * 1e-9;                            % time_ns -> s
  X = M(:,3:end);                               % 去掉 time_ns 与 layout.data_offset
  xr = reshape(X(k,:), 12, 11);                 % 第 k 步的 12x11 参考窗口（列主序）
EOF
