#pragma once

#include "double_click.hpp"
#include "pick.hpp"

#include <mujoco/mujoco.h>

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <utility>

struct GLFWwindow;

namespace hako::robots::physics
{
class IWorld;
}

namespace hako::robots::sensor::camera
{
class MujocoCameraRenderer;
}

/**
 * @brief Callback invoked after mjv_updateScene() and before mjr_render().
 *
 * This can be used to add debug geoms such as raycast lines to the MuJoCo scene.
 *
 * Notes:
 * - The callback is called while the MuJoCo viewer mutex is locked.
 * - The callback should be lightweight.
 * - The callback may append geoms to scene.geoms as long as scene.ngeom < scene.maxgeom.
 */
using ViewerOverlayCallback = std::function<void(mjvScene& scene)>;
using ViewerKeyCallback = std::function<void(int key, int action, int mods)>;

/**
 * @brief Callback invoked before mjv_updateScene().
 *
 * Use this for operations that mutate mjData or capture from the current
 * OpenGL context before the viewer scene is built.
 */
using ViewerPreRenderCallback = std::function<void()>;

enum class MujocoRenderWindowMode
{
    Visible,
    Hidden
};

class MujocoRenderRuntime
{
public:
    MujocoRenderRuntime(
        mjModel* model,
        mjData* data,
        bool& running_flag,
        std::mutex& mutex);
    MujocoRenderRuntime(
        mjModel* model,
        mjData* data,
        bool& running_flag,
        std::mutex& mutex,
        MujocoRenderWindowMode window_mode);
    MujocoRenderRuntime(
        mjModel* model,
        mjData* data,
        std::atomic_bool& running_flag,
        std::mutex& mutex);
    MujocoRenderRuntime(
        mjModel* model,
        mjData* data,
        std::atomic_bool& running_flag,
        std::mutex& mutex,
        MujocoRenderWindowMode window_mode);
    ~MujocoRenderRuntime();

    MujocoRenderRuntime(const MujocoRenderRuntime&) = delete;
    MujocoRenderRuntime& operator=(const MujocoRenderRuntime&) = delete;

    void SetOverlayCallback(ViewerOverlayCallback overlay);
    void SetPreRenderCallback(ViewerPreRenderCallback pre_render);
    /**
     * @brief Called once per loop pass, outside the viewer's mutex, before the
     * viewer takes it. Use it to serve work owned by this thread, such as
     * camera requests to the render server.
     */
    void SetIdleCallback(std::function<void()> idle);
    void SetKeyCallback(ViewerKeyCallback key_callback);
    /**
     * @brief Pick a point in the last drawn scene on the second left-button release.
     *
     * Each click must stay within 5 screen points of its press. The second press
     * must be within 5 points and 0.4 seconds of the first press, and its release
     * within 0.4 seconds of the second press. Ctrl or another button cancels
     * the gesture. A third click starts a new pair.
     *
     * The viewer holds the mutex during selection and releases it before calling
     * the callback on the viewer thread. The point is in world coordinates and
     * valid for the call. World geometry has body ID 0. A miss makes no call.
     * Pass an empty callback to disable picking.
     */
    void SetPickCallback(ViewerPickCallback pick_callback)
    {
        double_click_.Cancel();
        pick_callback_ = std::move(pick_callback);
    }
    bool SetFollowBody(const char* body_name);
    void Run();
    void MakeContextCurrent();
    bool HasVisibleWindow() const;

    std::shared_ptr<hako::robots::sensor::camera::MujocoCameraRenderer>
    CreateCameraRenderer(std::shared_ptr<hako::robots::physics::IWorld> world);

private:
    static void MouseButtonCallback(GLFWwindow* window, int button, int action, int mods);
    static void MouseMoveCallback(GLFWwindow* window, double xpos, double ypos);
    static void ScrollCallback(GLFWwindow* window, double xoffset, double yoffset);
    static void KeyboardCallback(GLFWwindow* window, int key, int scancode, int action, int mods);

    void Initialize();
    void UpdateFollowCamera();
    void ToggleFollowCamera();
    void HandleMouseButton(int button, int action, int mods);
    void HandleMouseMove(double xpos, double ypos);
    void HandleScroll(double yoffset);
    void HandleKeyboard(int key, int action, int mods);
    bool IsRunning() const;

    mjModel* model_;
    mjData* data_;
    bool* running_flag_ {nullptr};
    std::atomic_bool* atomic_running_flag_ {nullptr};
    std::mutex& mutex_;
    MujocoRenderWindowMode window_mode_ {MujocoRenderWindowMode::Visible};
    ViewerOverlayCallback overlay_;
    ViewerPreRenderCallback pre_render_;
    std::function<void()> idle_;
    ViewerKeyCallback key_callback_;
    ViewerPickCallback pick_callback_;
    DoubleClick double_click_;

    mjvCamera camera_ {};
    mjvCamera free_camera_ {};
    mjvOption option_ {};
    mjvScene scene_ {};
    mjrContext context_ {};
    GLFWwindow* window_ {nullptr};
    bool follow_camera_enabled_ {false};
    int follow_body_id_ {-1};
    double follow_yaw_offset_deg_ {0.0};
    double follow_elevation_deg_ {-15.0};
    double follow_distance_ {1.2};
    bool mouse_button_left_ {false};
    bool mouse_button_right_ {false};
    bool mouse_shift_down_ {false};
    double last_x_ {0.0};
    double last_y_ {0.0};
};

/**
 * @brief MuJoCo 3D viewer thread.
 *
 * This is the compatibility API used by existing samples.
 *
 * @param model MuJoCo model.
 * @param data MuJoCo data.
 * @param running_flag Simulation/viewer running flag.
 * @param mutex Mutex for synchronizing access to MuJoCo data.
 */
void viewer_thread(
    mjModel* model,
    mjData* data,
    bool& running_flag,
    std::mutex& mutex);

/**
 * @brief MuJoCo 3D viewer thread with overlay callback.
 *
 * The overlay callback is invoked after the normal MuJoCo scene is updated
 * and before rendering. This is intended for debug visualization such as:
 *
 * - ultrasonic sensor rays
 * - 2D LiDAR rays
 * - contact/debug markers
 * - temporary sensor diagnostics
 *
 * @param model MuJoCo model.
 * @param data MuJoCo data.
 * @param running_flag Simulation/viewer running flag.
 * @param mutex Mutex for synchronizing access to MuJoCo data.
 * @param overlay Callback used to append debug geoms to the scene.
 */
void viewer_thread_with_overlay(
    mjModel* model,
    mjData* data,
    bool& running_flag,
    std::mutex& mutex,
    ViewerOverlayCallback overlay);
