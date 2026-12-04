#ifndef BuffMpcBackend_H
#define BuffMpcBackend_H

#include <memory>
#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <Eigen/Eigen>
#include "uav_mpc/mpc_backend.h"

class Buff;
class BuffMPC;
struct BuffMpcConfig;

// FasterMPC(BuffMPC) 后端：
//   - 12 维平坦状态 [p3; psi; v3; psi_dot; a3; psi_ddot]，4 维输入 [jerk3; psi_ddd]
//   - N=10, dt=0.2（与 ACADO 同为 2 s 时域）
//   - 内部把 RefTraj 下采样到 0.2 s，并用 Flat2Ori 转成 [T_acc, wx, wy, wz]
//
// 调试输出（方案 A）：/mpc_debug/buff/* 全部使用标准消息，可直接
//   rostopic echo -b <bag> -p /mpc_debug/buff/<name> > <name>.csv
// 只在真正调用求解器的步发布，因此各 topic 的行序/行数严格对应同一个求解步。
class BuffMpcBackend : public MPCBackend
{
  public:
    explicit BuffMpcBackend(ros::NodeHandle& nh);
    ~BuffMpcBackend() override;

    bool init(const nav_msgs::Odometry& start_odom) override;
    void setReference(const Eigen::MatrixXd& acado_ref, const RefTraj& flat_ref) override;
    bool solve(const nav_msgs::Odometry& odom,
               const sensor_msgs::Imu& imu,
               Eigen::Vector4f& control) override;
    std::string name() const override { return "buffmpc"; }

  private:
    ros::NodeHandle& nh_;

    // 生成库对象与配置（配置必须在后端生命周期内常驻）
    std::unique_ptr<BuffMPC> lib_;
    std::unique_ptr<Buff> solver_;
    std::unique_ptr<BuffMpcConfig> cfg_;

    // 滑动窗口缓冲（fastermpc: 12x11 / 4x10）
    double x_ref_[132];
    double u_ref_[40];
    double state_seq_[132];
    double input_seq_[40];
    bool first_window_ = true;

    RefTraj flat_ref_;
    bool has_flat_ref_ = false;

    // 求解限频（默认 50 Hz）
    double solve_hz_ = 50.0;
    bool solved_once_ = false;
    ros::Time last_solve_time_;
    Eigen::Vector4f last_control_ = Eigen::Vector4f::Zero();

    // 由 odom 速度差分估计加速度（低通）
    Eigen::Vector3d last_v_ = Eigen::Vector3d::Zero();
    double last_v_stamp_ = -1.0;
    Eigen::Vector3d a_filtered_ = Eigen::Vector3d::Zero();

    // ---- 调试输出（/mpc_debug/buff/*）----
    bool debug_enable_ = true;
    unsigned int debug_seq_ = 0;
    ros::Publisher pub_meta_, pub_x0_, pub_flat_ref_, pub_x_ref_, pub_u_ref_,
        pub_state_seq_, pub_input_seq_, pub_control_,
        pub_pred_path_, pub_ref_path_, pub_flat_ref_path_;
    // 复用的消息对象，避免每步堆分配
    std_msgs::Float64MultiArray debug_arr_;
    nav_msgs::Path debug_pred_path_, debug_ref_path_, debug_flat_ref_path_;

    void buildConfig();
    void estimateFlatState(const nav_msgs::Odometry& odom, double x0[12]);
    void buildWindow(const double x0[12], double ref_state[12][11], double ref_input[4][10]);
    bool computeFlatControl(const double x0[12], const double a_pred[3],
                            const double u0[4], Eigen::Vector4f& control);

    // 调试发布
    void initDebugIO();
    void publishDebug(const double x0[12], const double a_pred[3], const double u0[4],
                      const Eigen::Vector4f& control, bool ok,
                      double scp_iter, double scp_time,
                      const ros::Time& odom_stamp, const ros::Time& solve_stamp);
    static geometry_msgs::PoseStamped flatPose(const double* x, const ros::Time& stamp);
    static geometry_msgs::PoseStamped samplePose(const RefSample& s, const ros::Time& stamp);
};

#endif
