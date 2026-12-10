cmake_minimum_required(VERSION 3.8)
project(iii_drone_simulation)

if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include(CTest)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(iii_drone_core REQUIRED)
find_package(iii_drone_configuration REQUIRED)
find_package(iii_drone_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(magnetic_charger_gripper_sim REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-common5 REQUIRED COMPONENTS io)
find_package(gz-math7 REQUIRED)
find_package(yaml-cpp REQUIRED)

find_package(gz-sim8 QUIET)
if(gz-sim8_FOUND)
  find_package(gz-msgs10 REQUIRED)
  find_package(gz-transport13 REQUIRED)
  set(III_DRONE_SIMULATION_GZ_SIM_TARGET gz-sim8::core)
  set(III_DRONE_SIMULATION_GZ_MSGS_TARGET gz-msgs10::core)
  set(III_DRONE_SIMULATION_GZ_TRANSPORT_TARGET gz-transport13::core)
else()
  find_package(gz-sim7 REQUIRED)
  find_package(gz-msgs9 REQUIRED)
  find_package(gz-transport12 REQUIRED)
  set(III_DRONE_SIMULATION_GZ_SIM_TARGET gz-sim7::core)
  set(III_DRONE_SIMULATION_GZ_MSGS_TARGET gz-msgs9::core)
  set(III_DRONE_SIMULATION_GZ_TRANSPORT_TARGET gz-transport12::core)
endif()

if(TARGET yaml-cpp::yaml-cpp)
  set(III_DRONE_SIMULATION_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  set(III_DRONE_SIMULATION_YAML_CPP_TARGET yaml-cpp)
else()
  message(FATAL_ERROR "yaml-cpp target not found")
endif()

# The simulated charger/gripper board is magnetic_charger_gripper_sim
# (src/magnetic-charger-gripper-ros2); III adds its bench interlock to it as a
# pluginlib plugin (bench_interlock_plugins.xml). The Gazebo latch it drives
# is the system plugin below.
add_library(iii_drone_simulation_bench_interlock SHARED src/iii_bench_interlock.cpp)
target_compile_features(iii_drone_simulation_bench_interlock PRIVATE cxx_std_17)
target_include_directories(iii_drone_simulation_bench_interlock PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(iii_drone_simulation_bench_interlock
  rclcpp
  rclcpp_lifecycle
  pluginlib
  iii_drone_interfaces
  magnetic_charger_gripper_sim
)
pluginlib_export_plugin_description_file(magnetic_charger_gripper_sim bench_interlock_plugins.xml)
install(TARGETS iii_drone_simulation_bench_interlock
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

add_library(iii_drone_mmwave_conductor_sensor_plugin SHARED
  src/mmwave_conductor_sensor_plugin.cpp
)
target_compile_features(iii_drone_mmwave_conductor_sensor_plugin PRIVATE cxx_std_17)
target_link_libraries(iii_drone_mmwave_conductor_sensor_plugin
    ${III_DRONE_SIMULATION_GZ_SIM_TARGET}
    gz-plugin2::requested
    ${III_DRONE_SIMULATION_GZ_MSGS_TARGET}
    ${III_DRONE_SIMULATION_GZ_TRANSPORT_TARGET}
    gz-common5::requested
    gz-math7::core
    ${III_DRONE_SIMULATION_YAML_CPP_TARGET}
)
ament_target_dependencies(iii_drone_mmwave_conductor_sensor_plugin
  rclcpp
  sensor_msgs
  iii_drone_interfaces
)
install(TARGETS iii_drone_mmwave_conductor_sensor_plugin DESTINATION lib)

add_library(iii_drone_sim_charger_gripper_plugin SHARED
  src/sim_charger_gripper_plugin.cpp
)
target_compile_features(iii_drone_sim_charger_gripper_plugin PRIVATE cxx_std_17)
target_include_directories(iii_drone_sim_charger_gripper_plugin PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(iii_drone_sim_charger_gripper_plugin
  PRIVATE
    ${III_DRONE_SIMULATION_GZ_SIM_TARGET}
    gz-plugin2::requested
    ${III_DRONE_SIMULATION_GZ_MSGS_TARGET}
    ${III_DRONE_SIMULATION_GZ_TRANSPORT_TARGET}
    gz-common5::requested
    gz-math7::core
    ${III_DRONE_SIMULATION_YAML_CPP_TARGET}
)
install(TARGETS iii_drone_sim_charger_gripper_plugin DESTINATION lib)

############
# Install ##
############
# Export information to downstream packages
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  iii_drone_simulation/ground_truth_frame_broadcaster.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME ground_truth_frame_broadcaster
)

install(PROGRAMS
  iii_drone_simulation/rate_limited_image_relay.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME rate_limited_image_relay
)

install(PROGRAMS
  iii_drone_simulation/simulated_lab_mocap_gateway.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME simulated_lab_mocap_gateway
)

# Export information to downstream packages
if(ROS_DISTRO IN_LIST ROS_DISTROS)
  ament_export_dependencies(ament_cmake rclcpp rosidl_default_runtime eigen3_cmake_module Eigen3 px4_msgs geometry_msgs sensor_msgs OpenCV)
else()
  ament_export_dependencies(ament_cmake rclcpp rosidl_default_runtime Eigen3 px4_msgs geometry_msgs sensor_msgs)
endif()

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(iii_drone_simulation_charger_gripper_jaws_test
    test/charger_gripper_jaws_test.cpp
  )
  if(TARGET iii_drone_simulation_charger_gripper_jaws_test)
    target_compile_features(iii_drone_simulation_charger_gripper_jaws_test PRIVATE cxx_std_17)
    target_include_directories(iii_drone_simulation_charger_gripper_jaws_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(iii_drone_simulation_charger_gripper_jaws_test gz-math7::core)
  endif()
  ament_add_gtest(iii_drone_simulation_bench_interlock_test
    test/bench_interlock_test.cpp
  )
  if(TARGET iii_drone_simulation_bench_interlock_test)
    target_compile_features(iii_drone_simulation_bench_interlock_test PRIVATE cxx_std_17)
    target_include_directories(iii_drone_simulation_bench_interlock_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(iii_drone_simulation_launch_smoke_test
    test/test_launch_smoke.py
  )

  # The node test picks its own coordinated ROS domains (never a live SIM/HIL
  # domain) and keeps discovery on this host.
  ament_add_pytest_test(iii_drone_simulation_lab_mocap_gateway_test
    test/test_simulated_lab_mocap_gateway.py
  )

  # The simulated board (magnetic_charger_gripper_sim) loads III's bench
  # interlock plugin and refuses a bench OPEN on the cable.
  ament_add_pytest_test(iii_drone_simulation_bench_interlock_plugin_test
    test/test_bench_interlock_plugin.py
    TIMEOUT 120
  )
endif()

ament_package()
