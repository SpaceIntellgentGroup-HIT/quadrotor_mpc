cmake_minimum_required(VERSION 3.0.2)
project(uav_mpc)
set(CMAKE_BUILD_TYPE "Release")
add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  nav_msgs
  Eigen3
  quadrotor_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES uav_mpc
#  CATKIN_DEPENDS roscpp rospy std_msgs
#  DEPENDS system_lib
)

add_library(mpc_solver
  externals/qpoases/SRC/Bounds.cpp
  externals/qpoases/SRC/Constraints.cpp
  externals/qpoases/SRC/CyclingManager.cpp
  externals/qpoases/SRC/Indexlist.cpp
  externals/qpoases/SRC/MessageHandling.cpp
  externals/qpoases/SRC/QProblem.cpp
  externals/qpoases/SRC/QProblemB.cpp
  externals/qpoases/SRC/SubjectTo.cpp
  externals/qpoases/SRC/Utils.cpp
  externals/qpoases/SRC/EXTRAS/SolutionAnalysis.cpp
  model/quadrotor_mpc_codegen/acado_qpoases_interface.cpp
  model/quadrotor_mpc_codegen/acado_integrator.c
  model/quadrotor_mpc_codegen/acado_solver.c
  model/quadrotor_mpc_codegen/acado_auxiliary_functions.c)
  
target_include_directories(mpc_solver PUBLIC
  model/quadrotor_mpc_codegen/
  externals/qpoases
  externals/qpoases/INCLUDE
  externals/qpoases/SRC)

# ---- FasterMPC(BuffMPC) 生成库 ----
# 由 MATLAB Coder 24.1 生成，源文件已 vendored 到 third_party/BuffMPC。
# 只收集顶层 *.cpp / *.c（examples/ interface/ 子目录不参与，与 FasterMPC 根 CMakeLists 一致）。
file(GLOB BUFFMPC_SOURCES CONFIGURE_DEPENDS
  ${PROJECT_SOURCE_DIR}/third_party/BuffMPC/*.cpp
  ${PROJECT_SOURCE_DIR}/third_party/BuffMPC/*.c)

add_library(buffmpc_solver STATIC ${BUFFMPC_SOURCES})
target_include_directories(buffmpc_solver PUBLIC
  ${PROJECT_SOURCE_DIR}/third_party/BuffMPC)
target_compile_definitions(buffmpc_solver PUBLIC MODEL=BuffMPC)
target_compile_options(buffmpc_solver PRIVATE -O3 -fwrapv)
set_target_properties(buffmpc_solver PROPERTIES
  CXX_STANDARD 11
  CXX_STANDARD_REQUIRED ON)

include_directories(
  include
  ${PROJECT_SOURCE_DIR}/model/quadrotor_mpc_codegen
  ${PROJECT_SOURCE_DIR}/externals/qpoases
  ${PROJECT_SOURCE_DIR}/third_party/BuffMPC
  ${PROJECT_SOURCE_DIR}/include
  ${EIGEN_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
)

add_executable(mpc_node
  src/mpc_node.cpp
  src/mpc_wrapper.cpp
  src/acado_backend.cpp
  src/buffmpc_backend.cpp
  src/ros_mission.cpp)
  
target_link_libraries(mpc_node
  mpc_solver
  buffmpc_solver
  ${catkin_LIBRARIES})
