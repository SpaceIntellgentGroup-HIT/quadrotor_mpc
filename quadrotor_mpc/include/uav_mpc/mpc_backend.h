#ifndef MPCBackend_H
#define MPCBackend_H

#include <string>
#include <vector>
#include <Eigen/Eigen>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>

// 后端无关的参考轨迹采样点（世界系，z 向上，与 odom 一致）
struct RefSample
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  Eigen::Vector3d a = Eigen::Vector3d::Zero();
  double yaw = 0.0;
};

// 后端无关的参考轨迹：dt 为相邻采样间隔，samples[0] 对应当前时刻
struct RefTraj
{
  double dt = 0.1;
  std::vector<RefSample> samples;
};

// MPC 后端统一接口：
//   - AcadoBackend   : 复用现有 ACADO 求解器（14 维参考 / T,w 输出）
//   - BuffMpcBackend : FasterMPC(BuffMPC)，内部完成 12 维平坦状态与 Flat2Ori 变换
// 两个后端对外都输出 control = [T_acc, wx, wy, wz]，与 publishcontrol() 直接兼容。
class MPCBackend
{
  public:
    virtual ~MPCBackend() {}

    virtual bool init(const nav_msgs::Odometry& start_odom) = 0;

    // acado_ref : 现有 14x(Ksample+1) 参考（ACADO 专用，BuffMPC 后端忽略）
    // flat_ref  : 平坦参考采样（BuffMPC 专用；ACADO 后端忽略）
    virtual void setReference(const Eigen::MatrixXd& acado_ref, const RefTraj& flat_ref) = 0;

    // 返回 control=[T_acc, wx, wy, wz]，成功返回 true
    virtual bool solve(const nav_msgs::Odometry& odom,
                       const sensor_msgs::Imu& imu,
                       Eigen::Vector4f& control) = 0;

    virtual std::string name() const = 0;
};

#endif
