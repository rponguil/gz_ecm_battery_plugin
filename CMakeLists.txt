cmake_minimum_required(VERSION 3.16)
project(gz_ecm_battery_plugin)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Gazebo release: taken from GZ_VERSION (harmonic, ionic, jetty), as ros_gz does, or
# detected from the newest gz-sim found. Each release fixes the major versions
# of the libraries it ships with.
if(DEFINED ENV{GZ_VERSION} AND NOT GZ_VERSION)
  set(GZ_VERSION "$ENV{GZ_VERSION}")
endif()
if(NOT GZ_VERSION)
  foreach(vendor gz_sim_vendor)
    find_package(${vendor} QUIET)
  endforeach()
  # From Jetty on, the CMake packages no longer carry the major version.
  find_package(gz-sim QUIET)
  find_package(gz-sim9 QUIET)
  if(gz-sim_FOUND)
    set(GZ_VERSION "jetty")
  elseif(gz-sim9_FOUND)
    set(GZ_VERSION "ionic")
  else()
    set(GZ_VERSION "harmonic")
  endif()
endif()
if(GZ_VERSION STREQUAL "jetty")
  set(GZ_SIM "gz-sim")
  set(GZ_COMMON "gz-common")
  set(GZ_TRANSPORT "gz-transport")
  set(GZ_MSGS "gz-msgs")
  set(GZ_PLUGIN "gz-plugin")
elseif(GZ_VERSION STREQUAL "ionic")
  set(GZ_SIM "gz-sim9")
  set(GZ_COMMON "gz-common6")
  set(GZ_TRANSPORT "gz-transport14")
  set(GZ_MSGS "gz-msgs11")
  set(GZ_PLUGIN "gz-plugin3")
elseif(GZ_VERSION STREQUAL "harmonic")
  set(GZ_SIM "gz-sim8")
  set(GZ_COMMON "gz-common5")
  set(GZ_TRANSPORT "gz-transport13")
  set(GZ_MSGS "gz-msgs10")
  set(GZ_PLUGIN "gz-plugin2")
else()
  message(FATAL_ERROR "Unsupported GZ_VERSION '${GZ_VERSION}' (harmonic, ionic or jetty)")
endif()
message(STATUS "gz_ecm_battery_plugin: building for Gazebo ${GZ_VERSION} (${GZ_SIM})")

# Inside a ROS 2 workspace the Gazebo libraries come from the gz_*_vendor
# packages; loading them first puts their install prefix on the search path.
# Outside ROS these are simply not found and the system packages are used.
foreach(vendor gz_sim_vendor gz_common_vendor gz_transport_vendor gz_msgs_vendor gz_plugin_vendor)
  find_package(${vendor} QUIET)
endforeach()

find_package(${GZ_SIM} REQUIRED)
find_package(${GZ_COMMON} REQUIRED)
find_package(${GZ_TRANSPORT} REQUIRED)
find_package(${GZ_MSGS} REQUIRED)
find_package(${GZ_PLUGIN} REQUIRED COMPONENTS register)

add_library(gz_ecm_battery_plugin SHARED
  src/EscBatteryPlugin.cc
)

target_include_directories(gz_ecm_battery_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(gz_ecm_battery_plugin PUBLIC
  ${GZ_SIM}
  ${GZ_COMMON}
  ${GZ_TRANSPORT}
  ${GZ_MSGS}
)

install(
  TARGETS gz_ecm_battery_plugin
  DESTINATION lib)

install(
  DIRECTORY include/
  DESTINATION include)

install(
  DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds)

option(BUILD_TESTING "Build gz_ecm_battery_plugin tests" ON)
if(BUILD_TESTING)
  find_package(GTest QUIET)
  if(GTest_FOUND)
    enable_testing()
    add_executable(test_esc_model test/test_esc_model.cc)
    target_include_directories(test_esc_model PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(test_esc_model GTest::gtest GTest::gtest_main)
    add_test(NAME test_esc_model COMMAND test_esc_model)
    add_executable(test_battery_pack test/test_battery_pack.cc)
    target_include_directories(test_battery_pack PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(test_battery_pack GTest::gtest GTest::gtest_main)
    add_test(NAME test_battery_pack COMMAND test_battery_pack)
  else()
    message(STATUS "gz_ecm_battery_plugin: GTest not found, skipping tests "
                    "(apt install libgtest-dev, or run inside a ROS 2 "
                    "workspace which provides it via ros-jazzy-gtest-vendor)")
  endif()
endif()

# Support both plain `cmake --build` and `colcon build` (ament_cmake) without
# forcing a ROS 2 dependency on the plugin code itself.
find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
  # Sourcing install/setup.bash adds the plugin to Gazebo's search path.
  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
  ament_package()
endif()
