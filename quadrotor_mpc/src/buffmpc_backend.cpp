#include "uav_mpc/buffmpc_backend.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "Buff.h"
#include "BuffMPC.h"
#include "BuffMPC_types.h"
#include "SCPConstraint.h"

// ---------------------------------------------------------------------------
// 与 cpp/main.cpp、matlab/gen_buffmpc_lib.m 对齐的规模与参数
// ---------------------------------------------------------------------------
namespace
{
constexpr int kStateDim = 12;
constexpr int kInputDim = 4;
constexpr int kN = 10;
constexpr int kConNumMax = 30;
constexpr int kDynamicDim = 3;
// /mpc_debug/buff/flat_ref 固定记录的点数（与 FSM 的 Ksample+1 = 21 对齐）
constexpr int kRefLogPoints = 21;
constexpr double kDt = 0.2;      // N=10, dt=0.2 => 时域 2.0 s
constexpr double kG = 9.8066;    // 与链路其余部分保持一致（z 向上，F = a + g e_z）

constexpr double kVlb = -2.5, kVub = 2.5;      // 速度上下界
constexpr double kRlb = -2.0, kRub = 2.0;      // 偏航角速度上下界
constexpr double kForceLb = 2.0, kForceUb = 12.0;
constexpr double kJerkLb = -50.0, kJerkUb = 50.0;
constexpr double kPosResLb = -0.5, kPosResUb = 0.5;
constexpr double kVResLb = -0.2, kVResUb = 0.2;

void ZeroParams(double D[360], double E[120], double c[30], double SFC_D[24],
                double SFC_c[8])
{
  std::fill(D, D + 360, 0.0);
  std::fill(E, E + 120, 0.0);
  std::fill(c, c + 30, 0.0);
  std::fill(SFC_D, SFC_D + 24, 0.0);
  std::fill(SFC_c, SFC_c + 8, 0.0);
}

void BuildSystem(struct0_T& sys)
{
  std::memset(&sys, 0, sizeof(sys));
  sys.Time = 60.0;
  sys.dt = kDt;
  // 与本仓库 cpp/main.cpp 一致：障碍保持原坐标（本场景轨迹不经过）
  const double obs_pos[6] = {3.0, 3.0, 4.0, 6.0, 6.0, 5.0};
  const double obs_r[2] = {1.0, 1.0};
  std::memcpy(sys.obs.Pos, obs_pos, sizeof(obs_pos));
  std::memcpy(sys.obs.r, obs_r, sizeof(obs_r));
  sys.StateDim = kStateDim;
  sys.InputDim = kInputDim;

  // A = I + [zeros(8,4) eye(8); zeros(4,4) zeros(4,8)] * dt
  for (int j = 0; j < kStateDim; ++j)
  {
    for (int i = 0; i < kStateDim; ++i)
    {
      double v = (i == j) ? 1.0 : 0.0;
      if (i < 8 && j == i + 4)
        v += kDt;
      sys.A[i + kStateDim * j] = v;
    }
  }
  // B = [zeros(8,4); eye(4)] * dt
  for (int j = 0; j < kInputDim; ++j)
  {
    for (int i = 0; i < kStateDim; ++i)
      sys.B[i + kInputDim * j] = (i == j + 8) ? kDt : 0.0;
  }
  sys.radius = 0.0;
}

void BuildParams(struct2_T& p)
{
  std::memset(&p, 0, sizeof(p));
  const double w[kStateDim] = {2.0, 2.0, 2.0, 2.0, 0.5, 0.5,
                               0.5, 0.5, 0.1, 0.1, 0.1, 0.1};
  for (int i = 0; i < kStateDim; ++i)
  {
    p.Q[i + kStateDim * i] = 1.0 * w[i];
    p.P[i + kStateDim * i] = 10.0 * w[i];
  }
  for (int i = 0; i < kInputDim; ++i)
    p.R[i + kInputDim * i] = 5.0;

  p.N = kN;
  p.SCP_Max = 3.0;
  p.SCP_Tol = 1e-3;
  p.ADMM_Max = 5.0;
  p.ADMM_Abs = 5e-3;
  p.ADMM_Rel = 1e-3;
  p.ADMM_Rho = 0.6;
  p.ADMM_Eta = 1.6;
  p.ADMM_Sigma = 1e-3;
  p.ADMM_Update = 50.0;
  p.ADMM_Adapt = 5.0;
  p.PIPG_Max = 300.0;
  p.PIPG_Rho = 1.6;
  p.PIPG_Tol = 3e-5;
  p.Omega = 600.0;
}

void BuildVarparams(struct3_T& v)
{
  std::memset(&v, 0, sizeof(v));
  // 未显式约束的 PIPG 通道必须为 ±Inf，否则解会被钳到 0
  for (int i = 0; i < kStateDim * kN + kInputDim * kN; ++i)
  {
    v.PIPG_c_lower[i] = -INFINITY;
    v.PIPG_c_upper[i] = INFINITY;
  }
  for (int k = 0; k < kN + 1; ++k)
  {
    v.D_struct[k].nr = 0;
    v.D_struct[k].nc = static_cast<unsigned int>(kStateDim);
    v.c_struct[k].nr = 0;
    v.c_struct[k].nc = 1;
    v.mu0_struct[k].nr = 0;
    v.mu0_struct[k].nc = 1;
    v.v0_struct[k].nr = 0;
    v.v0_struct[k].nc = 1;
  }
  for (int k = 0; k < kN; ++k)
  {
    v.E_struct[k].nr = 0;
    v.E_struct[k].nc = static_cast<unsigned int>(kInputDim);
  }
}

void BuildConstraints(cell_0& cons, cell_1& cons_term, const struct1_T& obs)
{
  double D[360], E[120], c[30], SFC_D[24], SFC_c[8];
  const double center0[3] = {0.0, 0.0, 0.0};
  const double pos0[3] = {0.0, 0.0, 0.0};
  const double var123[3] = {1.0, 2.0, 3.0};
  const double var567[3] = {5.0, 6.0, 7.0};
  const double var91011[3] = {9.0, 10.0, 11.0};

  const unsigned int kTypeObs = 0u;
  const unsigned int kTypeBox = 2u;
  const unsigned int kTypeSphereIn = 3u;
  const unsigned int kTypeInput = 4u;

  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons.f1.init(kTypeObs, obs.Pos, obs.r, 0.0, 0.0, center0, 0.0, D, E, c,
               SFC_D, SFC_c, var123);

  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons.f2.init(kTypeBox, pos0, 0.0, kVlb, kVub, center0, 0.0, D, E, c,
               SFC_D, SFC_c, var567);

  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons.f3.init(kTypeBox, pos0, 0.0, kRlb, kRub, center0, 0.0, D, E, c,
               SFC_D, SFC_c, 8.0);

  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons.f4.init(kTypeBox, pos0, 0.0, kForceLb - kG, center0, 0.0, D, E, c,
               SFC_D, SFC_c, 11.0);

  const double center_force[3] = {0.0, 0.0, -kG};
  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons.f5.init(kTypeSphereIn, pos0, 0.0, 0.0, 0.0, center_force, kForceUb, D, E, c,
               SFC_D, SFC_c, var91011);

  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons.f6.init(kTypeInput, pos0, 0.0, kJerkLb, kJerkUb, center0, 0.0, D, E, c,
               SFC_D, SFC_c, var123);

  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons.f7.init(kTypeInput, pos0, 0.0, kJerkLb, kJerkUb, center0, 0.0, D, E, c,
               SFC_D, SFC_c, 4.0);

  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons_term.f1.init(kTypeObs, obs.Pos, obs.r, 0.0, 0.0, center0, 0.0, D, E, c,
                    SFC_D, SFC_c, var123);
  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons_term.f2.init(kTypeBox, pos0, 0.0, kPosResLb, kPosResUb, center0, 0.0, D, E, c,
                    SFC_D, SFC_c, var123);
  ZeroParams(D, E, c, SFC_D, SFC_c);
  cons_term.f3.init(kTypeBox, pos0, 0.0, kVResLb, kVResUb, center0, 0.0, D, E, c,
                    SFC_D, SFC_c, var567);
}

void BuildConsNum(struct10_T& cn)
{
  cn.ConNumMax = static_cast<double>(kConNumMax);
  cn.DynamicDim = static_cast<double>(kDynamicDim);

  std::fill(cn.ObsNum, cn.ObsNum + (kN + 1), 0.0);
  std::fill(cn.BoxConsNum, cn.BoxConsNum + kN, 0.0);
  std::fill(cn.ForceConsNum, cn.ForceConsNum + kN, 0.0);
  std::fill(cn.InputBoxConsNum, cn.InputBoxConsNum + kN, 0.0);

  cn.BoxNum = 0.0;
  cn.ForNum = 0.0;
  cn.InpNum = 0.0;
  cn.ObsStart = 0.0;
  cn.ObsEnd = 0.0;
  cn.BoxStart = 0.0;
  cn.BoxEnd = 0.0;
  cn.ForStart = 0.0;
  cn.ForEnd = 0.0;
  cn.InpStart = 0.0;
  cn.InpEnd = 0.0;
}

double YawFromQuaternion(const geometry_msgs::Quaternion& q_msg)
{
  Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  Eigen::Vector3d zyx = q.toRotationMatrix().eulerAngles(2, 1, 0);
  double psi = zyx[0];
  if (psi > M_PI)
    psi -= 2.0 * M_PI;
  return psi;
}

bool AllFinite(const double* p, int n)
{
  for (int i = 0; i < n; ++i)
  {
    if (!std::isfinite(p[i]))
      return false;
  }
  return true;
}
}  // namespace

// 生成库需要的定长配置结构，必须在后端生命周期内常驻
struct BuffMpcConfig
{
  struct0_T System;
  struct2_T Params;
  struct3_T Varparams;
  struct10_T ConsNum;
  cell_0 constraints;
  cell_1 constraints_Term;
};

BuffMpcBackend::BuffMpcBackend(ros::NodeHandle& nh)
    : nh_(nh), lib_(new BuffMPC()), solver_(new Buff())
{
  std::fill(x_ref_, x_ref_ + 132, 0.0);
  std::fill(u_ref_, u_ref_ + 40, 0.0);
  std::fill(state_seq_, state_seq_ + 132, 0.0);
  std::fill(input_seq_, input_seq_ + 40, 0.0);
  initDebugIO();
}

BuffMpcBackend::~BuffMpcBackend() = default;

void BuffMpcBackend::buildConfig()
{
  cfg_.reset(new BuffMpcConfig());
  BuildSystem(cfg_->System);
  BuildParams(cfg_->Params);
  BuildVarparams(cfg_->Varparams);
  BuildConstraints(cfg_->constraints, cfg_->constraints_Term, cfg_->System.obs);
  BuildConsNum(cfg_->ConsNum);
}

bool BuffMpcBackend::init(const nav_msgs::Odometry& start_odom)
{
  ros::param::param<double>("~buffmpc/solve_hz", solve_hz_, 50.0);
  if (solve_hz_ <= 1.0)
    solve_hz_ = 50.0;

  buildConfig();
  lib_->BuffMPC_init(solver_.get(), &cfg_->Params, &cfg_->Varparams,
                     &cfg_->System, &cfg_->constraints, &cfg_->constraints_Term,
                     &cfg_->ConsNum);

  // 用初始位姿初始化窗口（悬停）
  double x0[kStateDim];
  estimateFlatState(start_odom, x0);
  double ref_state[kStateDim][kN + 1];
  double ref_input[kInputDim][kN];
  buildWindow(x0, ref_state, ref_input);
  for (int c = 0; c <= kN; ++c)
    for (int r = 0; r < kStateDim; ++r)
      x_ref_[r + kStateDim * c] = ref_state[r][c];
  for (int c = 0; c < kN; ++c)
    for (int r = 0; r < kInputDim; ++r)
      u_ref_[r + kInputDim * c] = ref_input[r][c];

  first_window_ = true;
  solved_once_ = false;
  last_control_.setZero();
  return true;
}

void BuffMpcBackend::setReference(const Eigen::MatrixXd& /*acado_ref*/, const RefTraj& flat_ref)
{
  flat_ref_ = flat_ref;
  has_flat_ref_ = !flat_ref_.samples.empty();
}

void BuffMpcBackend::estimateFlatState(const nav_msgs::Odometry& odom, double x0[12])
{
  const geometry_msgs::Point& p = odom.pose.pose.position;
  const geometry_msgs::Vector3& v = odom.twist.twist.linear;

  x0[0] = p.x;
  x0[1] = p.y;
  x0[2] = p.z;
  x0[3] = YawFromQuaternion(odom.pose.pose.orientation);
  x0[4] = v.x;
  x0[5] = v.y;
  x0[6] = v.z;
  x0[7] = odom.twist.twist.angular.z;

  // 加速度：odom 速度差分 + 一阶低通（SITL 下 odom 速度无噪声，够用）
  const Eigen::Vector3d v_cur(v.x, v.y, v.z);
  double t = odom.header.stamp.toSec();
  if (t <= 0.0)
    t = ros::Time::now().toSec();
  if (last_v_stamp_ > 0.0 && t > last_v_stamp_)
  {
    const double dt = t - last_v_stamp_;
    const Eigen::Vector3d a_raw = (v_cur - last_v_) / dt;
    a_filtered_ = 0.7 * a_filtered_ + 0.3 * a_raw;
  }
  last_v_ = v_cur;
  last_v_stamp_ = t;

  x0[8] = a_filtered_.x();
  x0[9] = a_filtered_.y();
  x0[10] = a_filtered_.z();
  x0[11] = 0.0;
}

void BuffMpcBackend::buildWindow(const double x0[12], double ref_state[12][11],
                                 double ref_input[4][10])
{
  if (!has_flat_ref_ || flat_ref_.samples.size() < 2 || flat_ref_.dt <= 0.0)
  {
    // 没有参考时退化为「原地悬停」
    for (int c = 0; c <= kN; ++c)
    {
      for (int r = 0; r < kStateDim; ++r)
        ref_state[r][c] = x0[r];
      ref_state[4][c] = 0.0;
      ref_state[5][c] = 0.0;
      ref_state[6][c] = 0.0;
      ref_state[7][c] = 0.0;
      ref_state[8][c] = 0.0;
      ref_state[9][c] = 0.0;
      ref_state[10][c] = 0.0;
      ref_state[11][c] = 0.0;
    }
    for (int c = 0; c < kN; ++c)
      for (int r = 0; r < kInputDim; ++r)
        ref_input[r][c] = 0.0;
    return;
  }

  const int ns = static_cast<int>(flat_ref_.samples.size());
  auto srcIndex = [&](int i) {
    double ti = i * kDt;
    int idx = static_cast<int>(std::lround(ti / flat_ref_.dt));
    return std::max(0, std::min(ns - 1, idx));
  };

  for (int i = 0; i <= kN; ++i)
  {
    const int idx = srcIndex(i);
    const RefSample& s = flat_ref_.samples[idx];
    const int ip = std::min(ns - 1, idx + 1);
    const int im = std::max(0, idx - 1);
    const double span = static_cast<double>(ip - im) * flat_ref_.dt;
    const double dpsi = (span > 1e-6) ? (flat_ref_.samples[ip].yaw - flat_ref_.samples[im].yaw) / span : 0.0;

    ref_state[0][i] = s.p.x();
    ref_state[1][i] = s.p.y();
    ref_state[2][i] = s.p.z();
    ref_state[3][i] = s.yaw;
    ref_state[4][i] = s.v.x();
    ref_state[5][i] = s.v.y();
    ref_state[6][i] = s.v.z();
    ref_state[7][i] = dpsi;
    ref_state[8][i] = s.a.x();
    ref_state[9][i] = s.a.y();
    ref_state[10][i] = s.a.z();
    ref_state[11][i] = 0.0;
  }

  // jerk 参考：对 0.2 s 采样后的加速度做差分；偏航三阶导置 0
  for (int i = 0; i < kN; ++i)
  {
    ref_input[0][i] = (ref_state[8][i + 1] - ref_state[8][i]) / kDt;
    ref_input[1][i] = (ref_state[9][i + 1] - ref_state[9][i]) / kDt;
    ref_input[2][i] = (ref_state[10][i + 1] - ref_state[10][i]) / kDt;
    ref_input[3][i] = 0.0;
  }
}

bool BuffMpcBackend::computeFlatControl(const double x0[12], const double a_pred[3],
                                        const double u0[4], Eigen::Vector4f& control)
{
  const Eigen::Vector3d ez(0.0, 0.0, 1.0);
  // 推力/姿态用“预测的下一节点加速度”，否则悬停时 a≈0 会永远只给 F=g，无法起始爬升
  const Eigen::Vector3d a(a_pred[0], a_pred[1], a_pred[2]);
  const double psi = x0[3];
  const double dpsi = x0[7];

  const Eigen::Vector3d F_vec = a + kG * ez;
  const double F = F_vec.norm();
  if (F < 1e-3)
    return false;

  const Eigen::Vector3d z_B = F_vec / F;
  const Eigen::Vector3d x_c(std::cos(psi), std::sin(psi), 0.0);
  Eigen::Vector3d y_B = z_B.cross(x_c);
  if (y_B.norm() < 1e-6)
    y_B = z_B.cross(Eigen::Vector3d(0.0, 1.0, 0.0));
  y_B.normalize();
  const Eigen::Vector3d x_B = y_B.cross(z_B);

  const Eigen::Vector3d jerk(u0[0], u0[1], u0[2]);
  const Eigen::Vector3d h_w = (jerk - z_B.dot(jerk) * z_B) / F;

  const double wx = -h_w.dot(y_B);
  const double wy = h_w.dot(x_B);
  const double wz = dpsi * ez.dot(z_B);

  control << static_cast<float>(F), static_cast<float>(wx),
      static_cast<float>(wy), static_cast<float>(wz);
  return true;
}

void BuffMpcBackend::initDebugIO()
{
  ros::param::param<bool>("~buffmpc/debug", debug_enable_, true);
  if (!debug_enable_)
    return;

  pub_meta_ = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_debug/buff/meta", 10);
  pub_x0_ = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_debug/buff/x0", 10);
  pub_flat_ref_ = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_debug/buff/flat_ref", 10);
  pub_x_ref_ = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_debug/buff/x_ref", 10);
  pub_u_ref_ = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_debug/buff/u_ref", 10);
  pub_state_seq_ = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_debug/buff/state_seq", 10);
  pub_input_seq_ = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_debug/buff/input_seq", 10);
  pub_control_ = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_debug/buff/control", 10);
  pub_pred_path_ = nh_.advertise<nav_msgs::Path>("/mpc_debug/buff/pred_path", 10);
  pub_ref_path_ = nh_.advertise<nav_msgs::Path>("/mpc_debug/buff/ref_path", 10);
  pub_flat_ref_path_ = nh_.advertise<nav_msgs::Path>("/mpc_debug/buff/flat_ref_path", 10);
}

geometry_msgs::PoseStamped BuffMpcBackend::flatPose(const double* x,
                                                    const ros::Time& stamp)
{
  // 平坦状态 [p3; psi; ...]，只取位置与偏航
  geometry_msgs::PoseStamped ps;
  ps.header.stamp = stamp;
  ps.header.frame_id = "world";
  ps.pose.position.x = x[0];
  ps.pose.position.y = x[1];
  ps.pose.position.z = x[2];
  ps.pose.orientation.w = std::cos(0.5 * x[3]);
  ps.pose.orientation.x = 0.0;
  ps.pose.orientation.y = 0.0;
  ps.pose.orientation.z = std::sin(0.5 * x[3]);
  return ps;
}

geometry_msgs::PoseStamped BuffMpcBackend::samplePose(const RefSample& s,
                                                      const ros::Time& stamp)
{
  geometry_msgs::PoseStamped ps;
  ps.header.stamp = stamp;
  ps.header.frame_id = "world";
  ps.pose.position.x = s.p.x();
  ps.pose.position.y = s.p.y();
  ps.pose.position.z = s.p.z();
  ps.pose.orientation.w = std::cos(0.5 * s.yaw);
  ps.pose.orientation.x = 0.0;
  ps.pose.orientation.y = 0.0;
  ps.pose.orientation.z = std::sin(0.5 * s.yaw);
  return ps;
}

void BuffMpcBackend::publishDebug(const double x0[12], const double a_pred[3],
                                  const double u0[4], const Eigen::Vector4f& control,
                                  bool ok, double scp_iter, double scp_time,
                                  const ros::Time& odom_stamp,
                                  const ros::Time& solve_stamp)
{
  ++debug_seq_;

  bool finite = AllFinite(x0, kStateDim) && AllFinite(state_seq_, 132) &&
                AllFinite(input_seq_, 40) && std::isfinite(control[0]) &&
                std::isfinite(control[1]) && std::isfinite(control[2]) &&
                std::isfinite(control[3]);

  // 1) meta: [seq, odom_stamp, solve_stamp, due, scp_iter, scp_time, solve_hz, finite]
  debug_arr_.data.assign({static_cast<double>(debug_seq_), odom_stamp.toSec(),
                          solve_stamp.toSec(), 1.0, scp_iter, scp_time, solve_hz_,
                          finite ? 1.0 : 0.0});
  pub_meta_.publish(debug_arr_);

  // 2) x0: 12 维平坦状态
  debug_arr_.data.assign(x0, x0 + kStateDim);
  pub_x0_.publish(debug_arr_);

  // 3) flat_ref: [dt, ns] + 21 x [p3, v3, a3, yaw]（不足补末点，无参考补 0）
  const int ns = static_cast<int>(flat_ref_.samples.size());
  debug_arr_.data.clear();
  debug_arr_.data.reserve(2 + 10 * kRefLogPoints);
  debug_arr_.data.push_back(flat_ref_.dt);
  debug_arr_.data.push_back(static_cast<double>(ns));
  for (int j = 0; j < kRefLogPoints; ++j)
  {
    if (ns > 0)
    {
      const RefSample& s = flat_ref_.samples[std::min(j, ns - 1)];
      debug_arr_.data.push_back(s.p.x());
      debug_arr_.data.push_back(s.p.y());
      debug_arr_.data.push_back(s.p.z());
      debug_arr_.data.push_back(s.v.x());
      debug_arr_.data.push_back(s.v.y());
      debug_arr_.data.push_back(s.v.z());
      debug_arr_.data.push_back(s.a.x());
      debug_arr_.data.push_back(s.a.y());
      debug_arr_.data.push_back(s.a.z());
      debug_arr_.data.push_back(s.yaw);
    }
    else
    {
      debug_arr_.data.insert(debug_arr_.data.end(), 10, 0.0);
    }
  }
  pub_flat_ref_.publish(debug_arr_);

  // 4/5) 求解器输入窗口（列主序 12x11 / 4x10）
  debug_arr_.data.assign(x_ref_, x_ref_ + kStateDim * (kN + 1));
  pub_x_ref_.publish(debug_arr_);
  debug_arr_.data.assign(u_ref_, u_ref_ + kInputDim * kN);
  pub_u_ref_.publish(debug_arr_);

  // 6/7) 求解器输出序列
  debug_arr_.data.assign(state_seq_, state_seq_ + kStateDim * (kN + 1));
  pub_state_seq_.publish(debug_arr_);
  debug_arr_.data.assign(input_seq_, input_seq_ + kInputDim * kN);
  pub_input_seq_.publish(debug_arr_);

  // 8) control: [a_pred3, u0_4, F, wx, wy, wz, ok]
  debug_arr_.data.assign({a_pred[0], a_pred[1], a_pred[2],
                          u0[0], u0[1], u0[2], u0[3],
                          static_cast<double>(control[0]),
                          static_cast<double>(control[1]),
                          static_cast<double>(control[2]),
                          static_cast<double>(control[3]),
                          ok ? 1.0 : 0.0});
  pub_control_.publish(debug_arr_);

  // 9) 预测轨迹（state_seq 的位置 + 偏航）
  debug_pred_path_.header.stamp = odom_stamp;
  debug_pred_path_.header.frame_id = "world";
  debug_pred_path_.poses.clear();
  for (int c = 0; c <= kN; ++c)
    debug_pred_path_.poses.push_back(flatPose(&state_seq_[kStateDim * c], odom_stamp));
  pub_pred_path_.publish(debug_pred_path_);

  // 10) 求解器参考窗口
  debug_ref_path_.header.stamp = odom_stamp;
  debug_ref_path_.header.frame_id = "world";
  debug_ref_path_.poses.clear();
  for (int c = 0; c <= kN; ++c)
    debug_ref_path_.poses.push_back(flatPose(&x_ref_[kStateDim * c], odom_stamp));
  pub_ref_path_.publish(debug_ref_path_);

  // 11) FSM 下发的原始参考（固定 21 点，保证 CSV 列稳定）
  debug_flat_ref_path_.header.stamp = odom_stamp;
  debug_flat_ref_path_.header.frame_id = "world";
  debug_flat_ref_path_.poses.clear();
  for (int j = 0; j < kRefLogPoints; ++j)
  {
    if (ns > 0)
      debug_flat_ref_path_.poses.push_back(
          samplePose(flat_ref_.samples[std::min(j, ns - 1)], odom_stamp));
    else
      debug_flat_ref_path_.poses.push_back(flatPose(x0, odom_stamp));
  }
  pub_flat_ref_path_.publish(debug_flat_ref_path_);
}

bool BuffMpcBackend::solve(const nav_msgs::Odometry& odom,
                           const sensor_msgs::Imu& /*imu*/,
                           Eigen::Vector4f& control)
{
  const ros::Time now = ros::Time::now();
  const bool due = !solved_once_ ||
                   (now - last_solve_time_).toSec() >= 1.0 / solve_hz_;
  if (!due)
  {
    control = last_control_;
    return solved_once_;
  }

  double x0[kStateDim];
  estimateFlatState(odom, x0);
  const ros::Time odom_stamp = odom.header.stamp.isZero() ? now : odom.header.stamp;

  double ref_state[kStateDim][kN + 1];
  double ref_input[kInputDim][kN];
  buildWindow(x0, ref_state, ref_input);

  // if (first_window_)
  // {
    for (int c = 0; c <= kN; ++c)
      for (int r = 0; r < kStateDim; ++r)
        x_ref_[r + kStateDim * c] = ref_state[r][c];
    for (int c = 0; c < kN; ++c)
      for (int r = 0; r < kInputDim; ++r)
        u_ref_[r + kInputDim * c] = ref_input[r][c];
    first_window_ = false;
  // }
  // else
  // {
  //   // 滑动窗口热启动：复用上一拍预测序列
  //   for (int c = 0; c < kN; ++c)
  //     for (int r = 0; r < kStateDim; ++r)
  //       x_ref_[r + kStateDim * c] = state_seq_[r + kStateDim * (c + 1)];
  //   for (int c = 0; c < kN - 1; ++c)
  //     for (int r = 0; r < kInputDim; ++r)
  //       u_ref_[r + kInputDim * c] = input_seq_[r + kInputDim * (c + 1)];
  //   for (int r = 0; r < kInputDim; ++r)
  //     u_ref_[r + kInputDim * (kN - 1)] = ref_input[r][kN - 1];
  // }
  // 第 1 列用实测状态覆盖，最后一列用参考目标
  for (int r = 0; r < kStateDim; ++r)
    x_ref_[r] = x0[r];
  for (int r = 0; r < kStateDim; ++r)
    x_ref_[r + kStateDim * kN] = ref_state[r][kN];

  double scp_iter = 0.0;
  double scp_time = 0.0;
  lib_->b_BuffMPC_step(solver_.get(), x_ref_, u_ref_, state_seq_, input_seq_,
                       &scp_iter, &scp_time);

  const double u0[kInputDim] = {input_seq_[0], input_seq_[1], input_seq_[2],
                                input_seq_[3]};
  // 取下一预测节点（t+dt）的加速度作为推力前馈
  const double a_pred[3] = {state_seq_[8 + kStateDim * 1],
                            state_seq_[9 + kStateDim * 1],
                            state_seq_[10 + kStateDim * 1]};
  const bool ok = computeFlatControl(x0, a_pred, u0, control);
  if (debug_enable_)
    publishDebug(x0, a_pred, u0, control, ok, scp_iter, scp_time, odom_stamp, now);
  last_control_ = control;
  last_solve_time_ = now;
  solved_once_ = true;
  return ok;
}
