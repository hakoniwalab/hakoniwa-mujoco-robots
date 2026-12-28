#pragma once

#include <mujoco/mujoco.h>

#include <functional>
#include <mutex>

using ViewerPickCallback = std::function<void(int body_id, const mjtNum point[3])>;

// Relative coordinates start at the bottom left. A miss returns -1.
inline int PickViewerPoint(
    const mjModel* model,
    const mjData* data,
    const mjvOption& option,
    const mjvScene& scene,
    mjtNum aspect,
    mjtNum relative_x,
    mjtNum relative_y,
    mjtNum point[3])
{
    // MuJoCo 4.2.0 writes to these outputs even though its header marks them nullable.
    int geom_id;
    int flex_id;
    int skin_id;
    return mjv_select(model, data, &option, aspect, relative_x, relative_y,
                      &scene, point, &geom_id, &flex_id, &skin_id);
}

inline void PickViewerWindowPoint(
    const mjModel* model,
    const mjData* data,
    const mjvOption& option,
    const mjvScene& scene,
    std::mutex& mutex,
    const ViewerPickCallback& callback,
    int width,
    int height,
    double x,
    double y)
{
    if (!callback || width <= 0 || height <= 0) {
        return;
    }
    mjtNum point[3] {};
    int body_id;
    {
        std::lock_guard<std::mutex> lock(mutex);
        body_id = PickViewerPoint(model, data, option, scene,
                                 static_cast<double>(width) / height, x / width, 1.0 - y / height, point);
    }
    if (body_id >= 0) {
        callback(body_id, point);
    }
}
