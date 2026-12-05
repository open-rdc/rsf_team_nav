cmake_minimum_required(VERSION 3.8)
project(rsf_bringup)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_executable(wheel_gyro_odom
  src/wheel_gyro_odom.cpp
)
target_compile_features(wheel_gyro_odom PUBLIC cxx_std_17)

ament_auto_add_executable(rsf_time_source
  src/rsf_time_source.cpp
)
target_compile_features(rsf_time_source PUBLIC cxx_std_17)

ament_auto_package(INSTALL_TO_SHARE
  launch
  config
)
