#ifndef AcadoBackend_H
#define AcadoBackend_H

#include <ros/ros.h>
#include "uav_mpc/mpc_backend.h"
#include "uav_mpc/mpc_wrapper.h"

// ACADO 后端：原样包住现有 MPCWrapper，行为保持不变。
class AcadoBackend : public MPCBackend
{
  public:
    explicit AcadoBackend(ros::NodeHandle& nh);
    ~AcadoBackend() override;

    bool init(const nav_msgs::Odometry& start_odom) override;
    void setReference(const Eigen::MatrixXd& acado_ref, const RefTraj& flat_ref) override;
    bool solve(const nav_msgs::Odometry& odom,
               const sensor_msgs::Imu& imu,
               Eigen::Vector4f& control) override;
    std::string name() const override { return "acado"; }

  private:
    ros::NodeHandle& nh_;
    MPCWrapper* wrapper_;
};

#endif
