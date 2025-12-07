// Copyright (c) 2019 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "carla/Debug.h"
#include "carla/sensor/data/Array.h"
#include "carla/sensor/s11n/HighFidelityRadarSerializer.h"
#include "carla/sensor/data/HighFidelityRadarData.h"

namespace carla {
namespace sensor {
namespace data {

  /// Measurement produced by a Radar. Consists of an array of RadarDetection.
  /// A RadarDetection contains 4 floats: velocity, azimuth, altitude and depth
  class HighFidelityRadarMeasurement : public Array<data::HighFidelityRadarDetection> {
    using Super = Array<data::HighFidelityRadarDetection>;
  protected:

    using Serializer = s11n::HighFidelityRadarSerializer;

    friend Serializer;

    explicit HighFidelityRadarMeasurement(RawData &&data)
      : Super(0u, std::move(data)) {}

  public:

    Super::size_type GetDetectionAmount() const {
      return Super::size();
    }
  };

} // namespace data
} // namespace sensor
} // namespace carla
