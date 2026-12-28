#pragma once

#include "physics/mujoco_frame_drawer.hpp"

#include <mutex>

namespace hako::robots::physics::impl
{

class OffscreenImageRenderer final : public hakoniwa::sensor_adapter::IImageRenderer
{
public:
    OffscreenImageRenderer(const mjModel* model, mjData* data)
        : model_(model), data_(data)
    {
    }

    bool render(const hakoniwa::sensor_adapter::RenderRequest* requests, std::size_t count,
                hakoniwa::sensor_adapter::RenderStatus* statuses) override
    {
        if (count == 0) {
            return true;
        }
        if (!requests || !statuses) {
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        try {
            if (!drawer_) {
                std::string error;
                auto drawer = std::make_unique<MujocoFrameDrawer>(std::make_unique<OffscreenRenderContext>());
                if (!drawer->open(model_, data_, error)) {
                    fail_render_requests(requests, count, statuses, error);
                    return false;
                }
                drawer_ = std::move(drawer);
            }
            return drawer_->draw(requests, count, statuses);
        } catch (const std::exception& e) {
            fail_render_requests(requests, count, statuses, std::string("rendering failed: ") + e.what());
        } catch (...) {
            fail_render_requests(requests, count, statuses, "rendering failed");
        }
        return false;
    }

    hakoniwa::sensor_adapter::ImageRendererCapabilities capabilities() const override
    {
        return image_renderer_capabilities();
    }

private:
    const mjModel* model_;
    mjData* data_;
    std::mutex mutex_;
    std::unique_ptr<MujocoFrameDrawer> drawer_;
};

}  // namespace hako::robots::physics::impl
