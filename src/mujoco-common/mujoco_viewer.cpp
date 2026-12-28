#include "viewer/mujoco_viewer.hpp"

#define GL_SILENCE_DEPRECATION

#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>

namespace {

int scene_geom_capacity(const mjModel* model)
{
    constexpr long long kMinimumCapacity = 2000;
    constexpr long long kMinimumReserve = 1000;
    const long long model_geoms = model == nullptr
        ? 0
        : std::max(0LL, static_cast<long long>(model->ngeom));
    const long long reserve = std::max(kMinimumReserve, model_geoms / 10);
    const long long requested = std::max(kMinimumCapacity, model_geoms + reserve);
    return static_cast<int>(std::min(
        requested,
        static_cast<long long>(std::numeric_limits<int>::max())));
}

}  // namespace

MujocoRenderRuntime::MujocoRenderRuntime(
    mjModel* model,
    mjData* data,
    bool& running_flag,
    std::mutex& mutex)
    : MujocoRenderRuntime(
          model,
          data,
          running_flag,
          mutex,
          MujocoRenderWindowMode::Visible)
{
}

MujocoRenderRuntime::MujocoRenderRuntime(
    mjModel* model,
    mjData* data,
    bool& running_flag,
    std::mutex& mutex,
    MujocoRenderWindowMode window_mode)
    : model_(model),
      data_(data),
      running_flag_(&running_flag),
      mutex_(mutex),
      window_mode_(window_mode)
{
    Initialize();
}

MujocoRenderRuntime::MujocoRenderRuntime(
    mjModel* model,
    mjData* data,
    std::atomic_bool& running_flag,
    std::mutex& mutex)
    : MujocoRenderRuntime(
          model,
          data,
          running_flag,
          mutex,
          MujocoRenderWindowMode::Visible)
{
}

MujocoRenderRuntime::MujocoRenderRuntime(
    mjModel* model,
    mjData* data,
    std::atomic_bool& running_flag,
    std::mutex& mutex,
    MujocoRenderWindowMode window_mode)
    : model_(model),
      data_(data),
      atomic_running_flag_(&running_flag),
      mutex_(mutex),
      window_mode_(window_mode)
{
    Initialize();
}

void MujocoRenderRuntime::Initialize()
{
    if (model_ == nullptr || data_ == nullptr) {
        throw std::invalid_argument("MujocoRenderRuntime requires non-null mjModel and mjData");
    }

    if (!glfwInit()) {
        const char* description = nullptr;
        const int error_code = glfwGetError(&description);
        std::string message = "[ERROR] GLFW initialization failed";
        if (error_code != GLFW_NO_ERROR) {
            message += " code=" + std::to_string(error_code);
            message += " msg=" + std::string(description != nullptr ? description : "<null>");
        }
        throw std::runtime_error(message);
    }

    glfwWindowHint(GLFW_VISIBLE, HasVisibleWindow() ? GLFW_TRUE : GLFW_FALSE);
    const int window_width = HasVisibleWindow() ? 800 : 1;
    const int window_height = HasVisibleWindow() ? 600 : 1;
    window_ = glfwCreateWindow(
        window_width,
        window_height,
        HasVisibleWindow() ? "MuJoCo Simulation Viewer" : "MuJoCo Render Runtime",
        nullptr,
        nullptr);
    if (window_ == nullptr) {
        glfwTerminate();
        throw std::runtime_error("[ERROR] GLFW window creation failed");
    }

    glfwSetWindowUserPointer(window_, this);
    MakeContextCurrent();
    glfwSwapInterval(1);
    if (HasVisibleWindow()) {
        glfwSetKeyCallback(window_, KeyboardCallback);
        glfwSetMouseButtonCallback(window_, MouseButtonCallback);
        glfwSetCursorPosCallback(window_, MouseMoveCallback);
        glfwSetScrollCallback(window_, ScrollCallback);
    }

    mjv_defaultCamera(&camera_);
    free_camera_ = camera_;
    follow_body_id_ = mj_name2id(model_, mjOBJ_BODY, "vehicle");
    mjv_defaultOption(&option_);
    mjv_defaultScene(&scene_);
    mjr_defaultContext(&context_);
    const int maxgeom = scene_geom_capacity(model_);
    std::cout << "[INFO] MuJoCo Viewer scene capacity: model_geoms="
              << model_->ngeom << " maxgeom=" << maxgeom << std::endl;
    mjv_makeScene(model_, &scene_, maxgeom);
    mjr_makeContext(model_, &context_, mjFONTSCALE_150);
}

MujocoRenderRuntime::~MujocoRenderRuntime()
{
    if (window_ != nullptr) {
        MakeContextCurrent();
        mjr_freeContext(&context_);
        mjv_freeScene(&scene_);
        glfwDestroyWindow(window_);
        window_ = nullptr;
        glfwTerminate();
    }
}

void MujocoRenderRuntime::SetOverlayCallback(ViewerOverlayCallback overlay)
{
    overlay_ = std::move(overlay);
}

void MujocoRenderRuntime::SetIdleCallback(std::function<void()> idle)
{
    idle_ = std::move(idle);
}

void MujocoRenderRuntime::SetPreRenderCallback(ViewerPreRenderCallback pre_render)
{
    pre_render_ = std::move(pre_render);
}

void MujocoRenderRuntime::SetKeyCallback(ViewerKeyCallback key_callback)
{
    key_callback_ = std::move(key_callback);
}

bool MujocoRenderRuntime::SetFollowBody(const char* body_name)
{
    if (body_name == nullptr || body_name[0] == '\0') {
        follow_body_id_ = -1;
        follow_camera_enabled_ = false;
        return false;
    }

    const int body_id = mj_name2id(model_, mjOBJ_BODY, body_name);
    if (body_id < 0) {
        std::cerr << "[WARN] Follow camera body not found: " << body_name << std::endl;
        follow_body_id_ = -1;
        follow_camera_enabled_ = false;
        return false;
    }

    follow_body_id_ = body_id;
    return true;
}

void MujocoRenderRuntime::UpdateFollowCamera()
{
    if (!follow_camera_enabled_ || follow_body_id_ < 0 || data_ == nullptr) {
        return;
    }

    const mjtNum* body_pos = &data_->xpos[3 * follow_body_id_];
    const mjtNum* body_mat = &data_->xmat[9 * follow_body_id_];
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    const double yaw_deg = std::atan2(
        static_cast<double>(body_mat[3]),
        static_cast<double>(body_mat[0])) * kRadToDeg;

    camera_.lookat[0] = body_pos[0];
    camera_.lookat[1] = body_pos[1];
    camera_.lookat[2] = body_pos[2] + 0.08;
    camera_.distance = follow_distance_;
    camera_.azimuth = 90.0 - yaw_deg + follow_yaw_offset_deg_;
    camera_.elevation = follow_elevation_deg_;
}

void MujocoRenderRuntime::ToggleFollowCamera()
{
    if (follow_body_id_ < 0) {
        std::cout << "[INFO] Camera follow target is not configured." << std::endl;
        return;
    }

    if (!follow_camera_enabled_) {
        free_camera_ = camera_;
        follow_camera_enabled_ = true;
        UpdateFollowCamera();
    } else {
        follow_camera_enabled_ = false;
        camera_ = free_camera_;
    }

    std::cout << "[INFO] Camera mode: "
              << (follow_camera_enabled_ ? "follow" : "free")
              << std::endl;
}

void MujocoRenderRuntime::Run()
{
    if (!HasVisibleWindow()) {
        return;
    }

    while (IsRunning() && !glfwWindowShouldClose(window_)) {
        int framebuffer_width = 0;
        int framebuffer_height = 0;
        glfwGetFramebufferSize(window_, &framebuffer_width, &framebuffer_height);
        const mjrRect viewport = {0, 0, framebuffer_width, framebuffer_height};

        // Outside the mutex: a requester may hold it while it waits for this work.
        if (idle_) {
            idle_();
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);

            if (pre_render_) {
                pre_render_();
            }

            UpdateFollowCamera();
            mjv_updateScene(
                model_,
                data_,
                &option_,
                nullptr,
                &camera_,
                mjCAT_ALL,
                &scene_);

            if (overlay_) {
                overlay_(scene_);
            }

            mjr_setBuffer(mjFB_WINDOW, &context_);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            mjr_render(viewport, &scene_, &context_);
        }

        glfwSwapBuffers(window_);
        glfwPollEvents();
    }
}

bool MujocoRenderRuntime::IsRunning() const
{
    if (atomic_running_flag_ != nullptr) {
        return atomic_running_flag_->load();
    }
    return running_flag_ != nullptr && *running_flag_;
}

void MujocoRenderRuntime::MakeContextCurrent()
{
    glfwMakeContextCurrent(window_);
}

bool MujocoRenderRuntime::HasVisibleWindow() const
{
    return window_mode_ == MujocoRenderWindowMode::Visible;
}

void MujocoRenderRuntime::MouseButtonCallback(GLFWwindow* window, int button, int action, int mods)
{
    auto* runtime = static_cast<MujocoRenderRuntime*>(glfwGetWindowUserPointer(window));
    if (runtime != nullptr) {
        runtime->HandleMouseButton(button, action, mods);
    }
}

void MujocoRenderRuntime::MouseMoveCallback(GLFWwindow* window, double xpos, double ypos)
{
    auto* runtime = static_cast<MujocoRenderRuntime*>(glfwGetWindowUserPointer(window));
    if (runtime != nullptr) {
        runtime->HandleMouseMove(xpos, ypos);
    }
}

void MujocoRenderRuntime::ScrollCallback(GLFWwindow* window, double xoffset, double yoffset)
{
    (void)xoffset;
    auto* runtime = static_cast<MujocoRenderRuntime*>(glfwGetWindowUserPointer(window));
    if (runtime != nullptr) {
        runtime->HandleScroll(yoffset);
    }
}

void MujocoRenderRuntime::KeyboardCallback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
    (void)scancode;
    auto* runtime = static_cast<MujocoRenderRuntime*>(glfwGetWindowUserPointer(window));
    if (runtime != nullptr) {
        runtime->HandleKeyboard(key, action, mods);
    }
}

void MujocoRenderRuntime::HandleMouseButton(int button, int action, int mods)
{
    mouse_button_left_ = (button == GLFW_MOUSE_BUTTON_RIGHT && action == GLFW_PRESS);
    mouse_button_right_ = (button == GLFW_MOUSE_BUTTON_MIDDLE && action == GLFW_PRESS);
    mouse_shift_down_ = (mods & GLFW_MOD_SHIFT) != 0;
    glfwGetCursorPos(window_, &last_x_, &last_y_);

    if (!pick_callback_) {
        return;
    }
    if (button != GLFW_MOUSE_BUTTON_LEFT) {
        double_click_.Cancel();
        return;
    }

    const bool ctrl = (mods & GLFW_MOD_CONTROL) != 0;
    const double time = glfwGetTime();
    if (action == GLFW_PRESS) {
        double_click_.Press(time, last_x_, last_y_, ctrl);
        return;
    }
    if (action == GLFW_RELEASE && double_click_.Release(time, last_x_, last_y_, ctrl)) {
        int width = 0;
        int height = 0;
        glfwGetWindowSize(window_, &width, &height);
        PickViewerWindowPoint(model_, data_, option_, scene_, mutex_, pick_callback_,
                              width, height, last_x_, last_y_);
    }
}

void MujocoRenderRuntime::HandleMouseMove(double xpos, double ypos)
{
    if (pick_callback_) {
        double_click_.Move(xpos, ypos);
    }
    if (!mouse_button_left_ && !mouse_button_right_) {
        return;
    }

    const double dx = xpos - last_x_;
    const double dy = ypos - last_y_;
    last_x_ = xpos;
    last_y_ = ypos;

    if (follow_camera_enabled_) {
        return;
    }

    int mode = mjMOUSE_MOVE_V;
    if (mouse_button_left_) {
        mode = mjMOUSE_ROTATE_H;
    } else if (mouse_shift_down_ && mouse_button_right_) {
        mode = mjMOUSE_ZOOM;
    }

    mjv_moveCamera(model_, mode, dx / 200.0, dy / 200.0, &camera_);
}

void MujocoRenderRuntime::HandleScroll(double yoffset)
{
    if (follow_camera_enabled_) {
        return;
    }
    mjv_moveCamera(model_, mjMOUSE_ZOOM, 0.0, 0.05 * yoffset, &camera_);
}

void MujocoRenderRuntime::HandleKeyboard(int key, int action, int mods)
{
    if (action == GLFW_PRESS && key == GLFW_KEY_ESCAPE) {
        glfwSetWindowShouldClose(window_, GLFW_TRUE);
    }
    if (action == GLFW_PRESS && key == GLFW_KEY_C) {
        ToggleFollowCamera();
    }
    if (key_callback_) {
        key_callback_(key, action, mods);
    }
}

void viewer_thread(
    mjModel* model,
    mjData* data,
    bool& running_flag,
    std::mutex& mutex)
{
    viewer_thread_with_overlay(
        model,
        data,
        running_flag,
        mutex,
        nullptr);
}

void viewer_thread_with_overlay(
    mjModel* model,
    mjData* data,
    bool& running_flag,
    std::mutex& mutex,
    ViewerOverlayCallback overlay)
{
    try {
        MujocoRenderRuntime runtime(model, data, running_flag, mutex);
        runtime.SetOverlayCallback(std::move(overlay));
        runtime.Run();
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
    }
}
