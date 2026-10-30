cmake_minimum_required(VERSION 3.22)
project(xovium_gazebo_reference LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(gz-sensors 10.1.1 EXACT REQUIRED)
find_package(gz-sensors-altimeter 10.1.1 EXACT REQUIRED)
find_package(gz-sensors-navsat 10.1.1 EXACT REQUIRED)
find_package(gz-sensors-magnetometer 10.1.1 EXACT REQUIRED)
add_executable(xovium-gazebo-reference numeric_reference.cpp)
target_link_libraries(xovium-gazebo-reference PRIVATE gz-sensors::gz-sensors gz-sensors::altimeter gz-sensors::navsat gz-sensors::magnetometer)
add_executable(xovium-sdf-sensor-reference sdf_sensor_reference.cpp)
find_package(tinyxml2 10.0.0 EXACT REQUIRED)
target_link_libraries(xovium-sdf-sensor-reference PRIVATE gz-sensors::gz-sensors tinyxml2::tinyxml2)

set(XOVIUM_REAL_GPS_REFERENCE "" CACHE PATH "Unmodified pinned Real GPS checkout for reference execution")
if(XOVIUM_REAL_GPS_REFERENCE)
  find_package(gz-math 9.3.0 EXACT REQUIRED)
  add_executable(xovium-real-gps-reference real_gps_reference.cpp
    ${XOVIUM_REAL_GPS_REFERENCE}/src/core/Receiver.cc
    ${XOVIUM_REAL_GPS_REFERENCE}/src/core/Almanac.cc
    ${XOVIUM_REAL_GPS_REFERENCE}/src/core/Geometry.cc)
  target_include_directories(xovium-real-gps-reference PRIVATE ${XOVIUM_REAL_GPS_REFERENCE}/include)
  target_link_libraries(xovium-real-gps-reference PRIVATE gz-math::gz-math)
endif()

find_package(gz-sensors-imu 10.1.1 EXACT REQUIRED)
add_executable(xovium-imu-reference imu_reference.cpp)
target_link_libraries(xovium-imu-reference PRIVATE gz-sensors::gz-sensors gz-sensors::imu)

find_package(gz-sensors-air_pressure 10.1.1 EXACT REQUIRED)
find_package(gz-sensors-air_speed 10.1.1 EXACT REQUIRED)
add_executable(xovium-atmosphere-reference atmosphere_reference.cpp)
target_link_libraries(xovium-atmosphere-reference PRIVATE gz-sensors::gz-sensors gz-sensors::air_pressure gz-sensors::air_speed)

find_package(gz-sensors-dvl 10.1.1 EXACT REQUIRED)
find_package(gz-rendering 10.0.2 EXACT REQUIRED)
add_executable(xovium-dvl-reference dvl_reference.cpp)
target_link_libraries(xovium-dvl-reference PRIVATE gz-sensors::gz-sensors gz-sensors::dvl gz-rendering::gz-rendering)
add_executable(xovium-dvl-environment-reference dvl_environment_reference.cpp)
target_link_libraries(xovium-dvl-environment-reference PRIVATE gz-sensors::gz-sensors gz-sensors::dvl gz-rendering::gz-rendering)

find_package(gz-sensors-force_torque 10.1.1 EXACT REQUIRED)
find_package(gz-sim 10.5.0 EXACT REQUIRED)
add_executable(xovium-force-torque-reference force_torque_reference.cpp)
target_link_libraries(xovium-force-torque-reference PRIVATE gz-sensors::gz-sensors gz-sensors::force_torque gz-sim::gz-sim)

add_executable(xovium-contact-reference contact_reference.cpp)
target_link_libraries(xovium-contact-reference PRIVATE gz-sim::gz-sim)

# Private implementation is included only in the reference executable; no Gazebo
# source is embedded in the Unreal module.
find_package(gz-plugin 4 REQUIRED COMPONENTS register)
set(XOVIUM_TACTILE_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/../../.build/gazebo-reference/gz-sim/src/systems/optical_tactile_plugin")
add_executable(xovium-optical-tactile-reference optical_tactile_reference.cpp ${XOVIUM_TACTILE_SOURCE}/Visualization.cc)
target_include_directories(xovium-optical-tactile-reference PRIVATE ${XOVIUM_TACTILE_SOURCE})
target_link_libraries(xovium-optical-tactile-reference PRIVATE gz-sim::gz-sim gz-plugin::register gz-rendering::gz-rendering)

find_package(gz-sensors-camera 10.1.1 EXACT REQUIRED)
find_package(gz-sensors-depth_camera 10.1.1 EXACT REQUIRED)
add_executable(xovium-camera-reference camera_reference.cpp)
target_link_libraries(xovium-camera-reference PRIVATE gz-sensors::camera gz-sensors::depth_camera gz-rendering::gz-rendering)

find_package(gz-sensors-rgbd_camera 10.1.1 EXACT REQUIRED)
add_executable(xovium-rgbd-reference rgbd_reference.cpp)
target_link_libraries(xovium-rgbd-reference PRIVATE gz-sensors::camera gz-sensors::rgbd_camera gz-sensors::depth_camera gz-rendering::gz-rendering)

find_package(gz-sensors-segmentation_camera 10.1.1 EXACT REQUIRED)
add_executable(xovium-segmentation-reference segmentation_reference.cpp)
target_link_libraries(xovium-segmentation-reference PRIVATE gz-sensors::camera gz-sensors::segmentation_camera gz-rendering::gz-rendering)

find_package(gz-sensors-boundingbox_camera 10.1.1 EXACT REQUIRED)
add_executable(xovium-bounding-box-reference bounding_box_reference.cpp)
target_link_libraries(xovium-bounding-box-reference PRIVATE gz-sensors::camera gz-sensors::boundingbox_camera gz-rendering::gz-rendering)

find_package(gz-sensors-thermal_camera 10.1.1 EXACT REQUIRED)
add_executable(xovium-thermal-reference thermal_reference.cpp)
target_link_libraries(xovium-thermal-reference PRIVATE gz-sensors::camera gz-sensors::thermal_camera gz-rendering::gz-rendering)

find_package(gz-common 7.4.0 EXACT REQUIRED COMPONENTS graphics)
add_executable(xovium-thermal-mesh-reference thermal_mesh_reference.cpp)
target_link_libraries(xovium-thermal-mesh-reference PRIVATE gz-common::graphics)

find_package(gz-sensors-wide_angle_camera 10.1.1 EXACT REQUIRED)
find_package(gz-rendering 10.0.2 EXACT REQUIRED COMPONENTS ogre2)
add_executable(xovium-wide-angle-reference wide_angle_reference.cpp)
target_link_libraries(xovium-wide-angle-reference PRIVATE gz-sensors::camera gz-sensors::wide_angle_camera gz-rendering::gz-rendering gz-rendering::ogre2)
find_package(PkgConfig REQUIRED)
pkg_check_modules(XOVIUM_OGRE2 REQUIRED IMPORTED_TARGET OGRE-2.3)
target_link_libraries(xovium-wide-angle-reference PRIVATE PkgConfig::XOVIUM_OGRE2)
add_executable(xovium-camera-visibility-reference camera_visibility_reference.cpp)
target_link_libraries(xovium-camera-visibility-reference PRIVATE gz-rendering::gz-rendering gz-rendering::ogre2 PkgConfig::XOVIUM_OGRE2)

# Brown distortion exists in Ogre, not Ogre2, in the same pinned release.
find_package(gz-rendering 10.0.2 EXACT REQUIRED COMPONENTS ogre)
find_package(fmt REQUIRED)
pkg_check_modules(XOVIUM_OGRE REQUIRED IMPORTED_TARGET OGRE OGRE-Paging OGRE-Terrain OGRE-Overlay)
add_executable(xovium-brown-camera-reference brown_camera_reference.cpp)
target_link_libraries(xovium-brown-camera-reference PRIVATE gz-sensors::camera gz-rendering::ogre PkgConfig::XOVIUM_OGRE fmt::fmt)

add_executable(xovium-trigger-reference trigger_reference.cpp)
target_link_libraries(xovium-trigger-reference PRIVATE gz-sensors::camera gz-rendering::gz-rendering)

find_package(gz-sensors-logical_camera 10.1.1 EXACT REQUIRED)
add_executable(xovium-logical-camera-reference logical_camera_reference.cpp)
target_link_libraries(xovium-logical-camera-reference PRIVATE gz-sensors::logical_camera)

add_executable(xovium-box-geometry-reference box_geometry_reference.cpp)
target_link_libraries(xovium-box-geometry-reference PRIVATE gz-sensors::camera gz-sensors::boundingbox_camera gz-rendering::gz-rendering gz-common::graphics)

find_package(gz-sensors-cpu_lidar 10.1.1 EXACT REQUIRED)
add_executable(xovium-cpu-lidar-reference cpu_lidar_reference.cpp)
target_link_libraries(xovium-cpu-lidar-reference PRIVATE gz-sensors::cpu_lidar gz-sim::gz-sim)

find_package(gz-sensors-gpu_lidar 10.1.1 EXACT REQUIRED)
find_package(gz-sensors-lidar 10.1.1 EXACT REQUIRED)
add_executable(xovium-gpu-lidar-reference gpu_lidar_reference.cpp)
target_link_libraries(xovium-gpu-lidar-reference PRIVATE gz-sensors::gpu_lidar gz-sensors::lidar gz-rendering::gz-rendering gz-rendering::ogre2 PkgConfig::XOVIUM_OGRE2)

find_package(gz-sim-logicalaudiosensorplugin-system 10.5.0 EXACT REQUIRED)
add_executable(xovium-logical-audio-reference logical_audio_reference.cpp)
target_include_directories(xovium-logical-audio-reference PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../../.build/gazebo-reference/gz-sim/src/systems/logical_audio_sensor_plugin")
target_link_libraries(xovium-logical-audio-reference PRIVATE gz-sim::gz-sim gz-sim::gz-sim-logicalaudiosensorplugin-system)

find_package(gz-sim-environmental-sensor-system 10.5.0 EXACT REQUIRED)
find_package(gz-math 9.3.0 EXACT REQUIRED)
add_executable(xovium-environmental-reference environmental_reference.cpp)
target_include_directories(xovium-environmental-reference PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../../.build/gazebo-reference/gz-sim/src/systems/environmental_sensor_system")
target_link_libraries(xovium-environmental-reference PRIVATE gz-sim::gz-sim gz-sim::gz-sim-environmental-sensor-system)

find_package(gz-common-io 7.4.0 EXACT REQUIRED)
find_package(gz-sim-environment-preload-system 10.5.0 EXACT REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Core)
add_executable(xovium-environmental-csv-reference environmental_csv_reference.cpp)
target_link_libraries(xovium-environmental-csv-reference PRIVATE gz-sim::gz-sim gz-common::io gz-sim::gz-sim-environment-preload-system Qt6::Core)

add_executable(xovium-touch-reference touch_reference.cpp)
target_link_libraries(xovium-touch-reference PRIVATE gz-sim::gz-sim)
