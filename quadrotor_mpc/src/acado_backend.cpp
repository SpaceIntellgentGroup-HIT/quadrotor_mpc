#include "uav_mpc/acado_backend.h"

AcadoBackend::AcadoBackend(ros::NodeHandle& nh) : nh_(nh)
{
  wrapper_ = new MPCWrapper(nh_);
}

AcadoBackend::~AcadoBackend()
{
  delete wrapper_;
}

bool AcadoBackend::init(const nav_msgs::Odometry& start_odom)
{
  nav_msgs::Odometry odom = start_odom;
  return wrapper_->initSolver(odom);
}

void AcadoBackend::setReference(const Eigen::MatrixXd& acado_ref, const RefTraj& /*flat_ref*/)
{
  wrapper_->gerReference(acado_ref);
}

bool AcadoBackend::solve(const nav_msgs::Odometry& odom,
                         const sensor_msgs::Imu& /*imu*/,
                         Eigen::Vector4f& control)
{
  nav_msgs::Odometry odom_copy = odom;
  return wrapper_->getSolution(odom_copy, control);
}
