cmake_minimum_required(VERSION 3.16)

project(hakoniwa_sensor_adapter_gazebo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The public interface (hakoniwa-sensor-adapter), checked out next to this repository by default.
set(HAKONIWA_SENSOR_ADAPTER_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../hakoniwa-sensor-adapter"
    CACHE PATH "hakoniwa-sensor-adapter checkout")
add_subdirectory(${HAKONIWA_SENSOR_ADAPTER_ROOT} hakoniwa-sensor-adapter)

# The non-rendering components of gz-sensors used by the adapters.
# The LiDAR needs the CPU LiDAR of gz-sensors 10.2 or later; without it the implementation has no LiDAR.
find_package(gz-sensors QUIET COMPONENTS cpu_lidar)
set(HAKONIWA_SENSOR_ADAPTER_GAZEBO_LIDAR OFF)
if(TARGET gz-sensors::cpu_lidar)
    set(HAKONIWA_SENSOR_ADAPTER_GAZEBO_LIDAR ON)
endif()
message(STATUS "LiDAR (gz-sensors cpu_lidar): ${HAKONIWA_SENSOR_ADAPTER_GAZEBO_LIDAR}")
find_package(gz-sensors REQUIRED COMPONENTS imu magnetometer air_pressure navsat force_torque)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(sdformat REQUIRED)
# JSON definition files (the form a JSON-only host reads; tools/sdf_json.py).
find_package(nlohmann_json 3.11 REQUIRED)

add_library(hakoniwa_sensor_adapter_gazebo
    src/gz_imu_sensor_adapter.cpp
    src/gz_mag_sensor_adapter.cpp
    src/gz_baro_sensor_adapter.cpp
    src/gz_gps_sensor_adapter.cpp
    src/gz_force_torque_sensor_adapter.cpp
    src/gz_joint_sensor_adapter.cpp
    src/gazebo_implementation.cpp)
target_include_directories(hakoniwa_sensor_adapter_gazebo
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(hakoniwa_sensor_adapter_gazebo
    PUBLIC hakoniwa_sensor_adapter
    PRIVATE
        gz-sensors::imu gz-sensors::magnetometer gz-sensors::air_pressure gz-sensors::navsat gz-sensors::force_torque
        gz-transport::gz-transport gz-msgs::gz-msgs sdformat::sdformat nlohmann_json::nlohmann_json)
if(HAKONIWA_SENSOR_ADAPTER_GAZEBO_LIDAR)
    target_sources(hakoniwa_sensor_adapter_gazebo PRIVATE src/gz_lidar_sensor_adapter.cpp)
    target_compile_definitions(hakoniwa_sensor_adapter_gazebo PUBLIC HAKONIWA_SENSOR_ADAPTER_GAZEBO_LIDAR)
    target_link_libraries(hakoniwa_sensor_adapter_gazebo PRIVATE gz-sensors::cpu_lidar)
endif()

# Rays into a Gazebo world that a host hands over need gz-sim, and the kind of world in hakoniwa-sensor-adapter.
set(HAKONIWA_SENSOR_ADAPTER_GAZEBO_RAYS OFF)
set(_gazebo_rays)
find_package(gz-sim QUIET)
file(STRINGS ${HAKONIWA_SENSOR_ADAPTER_ROOT}/include/hakoniwa/sensor_adapter/ray_caster_provider.hpp _has_gazebo_world
    REGEX "kGazebo")
set(_has_raycast_component)
if(TARGET gz-sim::gz-sim)
    get_target_property(_gz_sim_includes gz-sim::gz-sim INTERFACE_INCLUDE_DIRECTORIES)
    find_file(_has_raycast_component gz/sim/components/RaycastData.hh PATHS ${_gz_sim_includes} NO_DEFAULT_PATH)
endif()
if(TARGET gz-sim::gz-sim AND _has_gazebo_world AND _has_raycast_component)
    set(HAKONIWA_SENSOR_ADAPTER_GAZEBO_RAYS ON)
    set(_gazebo_rays RAY_CASTER)
    target_sources(hakoniwa_sensor_adapter_gazebo PRIVATE src/gz_ray_cast_world.cpp)
    target_link_libraries(hakoniwa_sensor_adapter_gazebo PRIVATE gz-sim::gz-sim)
    file(STRINGS ${_has_raycast_component} _needs_raycast REGEX "NeedsRaycast")
    if(_needs_raycast)
        target_compile_definitions(hakoniwa_sensor_adapter_gazebo PRIVATE HAKO_GZ_SIM_NEEDS_RAYCAST)
    endif()
endif()
message(STATUS "Rays into a host's Gazebo world (gz-sim): ${HAKONIWA_SENSOR_ADAPTER_GAZEBO_RAYS}")

# The implementation as a shared library, for hosts that open it by its name "gazebo"
# (docs/spec/implementation-loader.md of hakoniwa-sensor-adapter).
if(COMMAND hakoniwa_sensor_adapter_add_implementation_library)
    set_target_properties(hakoniwa_sensor_adapter_gazebo PROPERTIES POSITION_INDEPENDENT_CODE ON)
    hakoniwa_sensor_adapter_add_implementation_library(hakoniwa_gazebo_sensors
        NAME gazebo LIBRARIES hakoniwa_sensor_adapter_gazebo ${_gazebo_rays})
else()
    message(STATUS "hakoniwa_gazebo_sensors is not built: this hakoniwa-sensor-adapter has no implementation loader")
endif()

option(HAKONIWA_SENSOR_ADAPTER_GAZEBO_BUILD_TESTS "Build the Gazebo adapter tests" OFF)

if(HAKONIWA_SENSOR_ADAPTER_GAZEBO_BUILD_TESTS)
    enable_testing()
    add_executable(gz_imu_sensor_adapter_test test/gz_imu_sensor_adapter_test.cpp)
    target_link_libraries(gz_imu_sensor_adapter_test PRIVATE hakoniwa_sensor_adapter_gazebo)
    target_compile_definitions(gz_imu_sensor_adapter_test
        PRIVATE HAKO_GZ_TEST_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    add_test(NAME gz_imu_sensor_adapter COMMAND gz_imu_sensor_adapter_test)

    add_executable(gz_mag_baro_gps_sensor_adapter_test test/gz_mag_baro_gps_sensor_adapter_test.cpp)
    target_link_libraries(gz_mag_baro_gps_sensor_adapter_test PRIVATE hakoniwa_sensor_adapter_gazebo)
    target_compile_definitions(gz_mag_baro_gps_sensor_adapter_test
        PRIVATE HAKO_GZ_TEST_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    add_test(NAME gz_mag_baro_gps_sensor_adapter COMMAND gz_mag_baro_gps_sensor_adapter_test)

    add_executable(gz_force_torque_sensor_adapter_test test/gz_force_torque_sensor_adapter_test.cpp)
    target_link_libraries(gz_force_torque_sensor_adapter_test PRIVATE hakoniwa_sensor_adapter_gazebo)
    target_compile_definitions(gz_force_torque_sensor_adapter_test
        PRIVATE HAKO_GZ_TEST_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    add_test(NAME gz_force_torque_sensor_adapter COMMAND gz_force_torque_sensor_adapter_test)

    if(HAKONIWA_SENSOR_ADAPTER_GAZEBO_LIDAR)
        add_executable(gz_lidar_sensor_adapter_test test/gz_lidar_sensor_adapter_test.cpp)
        target_link_libraries(gz_lidar_sensor_adapter_test PRIVATE hakoniwa_sensor_adapter_gazebo)
        target_compile_definitions(gz_lidar_sensor_adapter_test
            PRIVATE HAKO_GZ_TEST_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
                    HAKO_GZ_TEST_BINARY_DIR="${CMAKE_CURRENT_BINARY_DIR}")
        add_test(NAME gz_lidar_sensor_adapter COMMAND gz_lidar_sensor_adapter_test)
    endif()

    if(HAKONIWA_SENSOR_ADAPTER_GAZEBO_RAYS AND HAKONIWA_SENSOR_ADAPTER_GAZEBO_LIDAR)
        add_executable(gz_ray_cast_world_test test/gz_ray_cast_world_test.cpp)
        target_link_libraries(gz_ray_cast_world_test PRIVATE hakoniwa_sensor_adapter_gazebo gz-sim::gz-sim)
        target_compile_definitions(gz_ray_cast_world_test PRIVATE HAKO_GZ_TEST_BINARY_DIR="${CMAKE_CURRENT_BINARY_DIR}")
        add_test(NAME gz_ray_cast_world COMMAND gz_ray_cast_world_test)
    endif()

    add_executable(gazebo_implementation_test test/gazebo_implementation_test.cpp)
    target_link_libraries(gazebo_implementation_test PRIVATE hakoniwa_sensor_adapter_gazebo)
    target_compile_definitions(gazebo_implementation_test
        PRIVATE HAKO_GZ_TEST_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
                HAKO_GZ_TEST_BINARY_DIR="${CMAKE_CURRENT_BINARY_DIR}")
    add_test(NAME gazebo_implementation COMMAND gazebo_implementation_test)

    if(TARGET hakoniwa_gazebo_sensors AND TARGET hakoniwa_sensor_adapter_loader)
        add_executable(implementation_library_test test/implementation_library_test.cpp)
        target_link_libraries(implementation_library_test PRIVATE hakoniwa_sensor_adapter_gazebo hakoniwa_sensor_adapter_loader)
            add_test(NAME implementation_library COMMAND implementation_library_test
            $<TARGET_FILE:hakoniwa_gazebo_sensors> "${CMAKE_CURRENT_SOURCE_DIR}/config/imu-noise.json")
    endif()
endif()
