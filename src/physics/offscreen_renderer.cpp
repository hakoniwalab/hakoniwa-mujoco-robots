#include "offscreen_image_renderer.hpp"

namespace hako::robots::physics {

std::shared_ptr<hakoniwa::sensor_adapter::IImageRenderer> create_offscreen_renderer(
    const mjModel* model, mjData* data)
{
    return std::make_shared<impl::OffscreenImageRenderer>(model, data);
}

} // namespace hako::robots::physics
