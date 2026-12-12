#pragma once

#include <memory>
#include <string>

#include "hakoniwa/sensor_adapter/baro_sensor_adapter.hpp"

namespace hakoniwa::imu_gnss_sensors {

/**
 * @brief Creates a baro adapter backed by the Hakoniwa BarometricModel (sensor model v2).
 *
 * setup.config_path is a sensor configuration JSON file (components.sensors; the
 * schema is the sensor definition of hakoniwa-sensor-adapter). The mount must be zero (the host applies the mounting pose).
 */
std::unique_ptr<hakoniwa::sensor_adapter::IBaroSensorAdapter> create_hakoniwa_baro_sensor_adapter(
    const hakoniwa::sensor_adapter::BaroAdapterSetup& setup, std::string& error);

}  // namespace hakoniwa::imu_gnss_sensors
