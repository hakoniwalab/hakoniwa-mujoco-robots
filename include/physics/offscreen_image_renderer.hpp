#pragma once

#include "hakoniwa/sensor_adapter/range_image_sensor_adapter.hpp"

#include <memory>

struct mjModel_;
struct mjData_;
using mjModel = mjModel_;
using mjData = mjData_;

namespace hako::robots::physics {

// The model and data must outlive the renderer. Link hako-offscreen-renderer.
std::shared_ptr<hakoniwa::sensor_adapter::IImageRenderer> create_offscreen_renderer(
    const mjModel* model, mjData* data);

} // namespace hako::robots::physics
