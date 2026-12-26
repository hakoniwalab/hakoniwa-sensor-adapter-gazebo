#pragma once

#include <memory>
#include <string>

#include "hakoniwa/sensor_adapter/lidar_sensor_adapter.hpp"

namespace hakoniwa::sensor_adapter::gazebo {

/**
 * @brief Creates a LiDAR adapter (2D or 3D) backed by gz-sensors' CpuLidarSensor.
 *
 * The sensor does not render: setup.ray_caster casts its rays into the host's world, and is
 * required. setup.config_path is an SDFormat file with a <sensor type="lidar">, or its JSON form;
 * see the README. No Gazebo type appears in this header. Returns nullptr and sets error on failure.
 */
std::unique_ptr<ILidarSensorAdapter> create_gz_lidar_sensor_adapter(const LidarAdapterSetup& setup, std::string& error);

}  // namespace hakoniwa::sensor_adapter::gazebo
