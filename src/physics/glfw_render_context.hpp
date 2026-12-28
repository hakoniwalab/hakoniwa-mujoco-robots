#pragma once

#include "physics/render_context.hpp"

#include <GLFW/glfw3.h>

#include <mutex>

namespace hako::robots::physics::impl
{

namespace glfw_context_detail
{

// GLFW is initialised once per process and terminated with its last user, unless
// the host had initialised it already (a viewer in the same process owns it then).
inline std::mutex& glfw_mutex()
{
    static std::mutex mutex;
    return mutex;
}

inline int& glfw_users()
{
    static int users = 0;
    return users;
}

inline bool& glfw_owned()
{
    static bool owned = false;
    return owned;
}

inline bool acquire_glfw()
{
    std::lock_guard<std::mutex> lock(glfw_mutex());
    if (glfw_users() == 0) {
        glfwGetError(nullptr);
        glfwGetTime();
        const bool initialised = glfwGetError(nullptr) != GLFW_NOT_INITIALIZED;
        if (!initialised && !glfwInit()) {
            return false;
        }
        glfw_owned() = !initialised;
    }
    ++glfw_users();
    return true;
}

inline void release_glfw()
{
    std::lock_guard<std::mutex> lock(glfw_mutex());
    --glfw_users();
    if (glfw_users() == 0 && glfw_owned()) {
        glfwTerminate();
    }
}

}  // namespace glfw_context_detail

// Create, use and destroy on the render server thread (the main thread on macOS).
class GlfwRenderContext final : public IRenderContext
{
public:
    ~GlfwRenderContext() override
    {
        if (window_ != nullptr) {
            if (glfwGetCurrentContext() == window_) {
                glfwMakeContextCurrent(nullptr);
            }
            glfwDestroyWindow(window_);
            glfw_context_detail::release_glfw();
        }
    }

    bool open(std::string& error) override
    {
        if (!glfw_context_detail::acquire_glfw()) {
            error = "GLFW could not be initialised (no display?)";
            return false;
        }
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        window_ = glfwCreateWindow(1, 1, "hakoniwa-render-server", nullptr, nullptr);
        // The hint must not leak into the host's windows.
        glfwDefaultWindowHints();
        if (window_ == nullptr) {
            glfw_context_detail::release_glfw();
            error = "could not create a hidden OpenGL window for offscreen rendering";
            return false;
        }
        return true;
    }

    bool make_current(std::string& error) override
    {
        previous_ = glfwGetCurrentContext();
        glfwMakeContextCurrent(window_);
        if (glfwGetCurrentContext() != window_) {
            const char* reason = nullptr;
            glfwGetError(&reason);
            error = reason ? reason : "could not make the hidden OpenGL window current";
            restore();
            return false;
        }
        return true;
    }

    void restore() noexcept override
    {
        glfwMakeContextCurrent(previous_);
    }

private:
    GLFWwindow* window_ {nullptr};
    GLFWwindow* previous_ {nullptr};
};

}  // namespace hako::robots::physics::impl
