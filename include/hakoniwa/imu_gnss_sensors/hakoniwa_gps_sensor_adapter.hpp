#pragma once

#include <memory>
#include <string>

#include "hakoniwa/sensor_adapter/gps_sensor_adapter.hpp"

namespace hakoniwa::imu_gnss_sensors {

/**
 * @brief Creates a gps adapter backed by the Hakoniwa GpsModel (sensor model v2).
 *
 * setup.config_path is a sensor configuration JSON file (components.sensors; the
 * schema is the sensor definition of hakoniwa-sensor-adapter). The mount must be zero (the host applies the mounting pose).
 */
std::unique_ptr<hakoniwa::sensor_adapter::IGpsSensorAdapter> create_hakoniwa_gps_sensor_adapter(
    const hakoniwa::sensor_adapter::GpsAdapterSetup& setup, std::string& error);

}  // namespace hakoniwa::imu_gnss_sensors
