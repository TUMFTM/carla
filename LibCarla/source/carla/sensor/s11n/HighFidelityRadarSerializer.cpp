// Copyright (c) 2019 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "carla/sensor/s11n/HighFidelityRadarSerializer.h"

#include "carla/sensor/data/HighFidelityRadarMeasurement.h"

namespace carla {
namespace sensor {
namespace s11n {

  SharedPtr<SensorData> HighFidelityRadarSerializer::Deserialize(RawData &&data) {
    return SharedPtr<data::HighFidelityRadarMeasurement>(
        new data::HighFidelityRadarMeasurement{std::move(data)});
  }

} // namespace s11n
} // namespace sensor
} // namespace carla