#pragma once

#include "physics/render_context.hpp"

#include <cstdio>

#if defined(__APPLE__)
#ifndef GL_SILENCE_DEPRECATION
#define GL_SILENCE_DEPRECATION
#endif
#include <OpenGL/OpenGL.h>
#elif defined(__linux__)
#include <EGL/egl.h>
#include <EGL/eglext.h>

#include <mutex>
#include <vector>
#else
#error "Offscreen rendering requires CGL on macOS or EGL on Linux"
#endif

namespace hako::robots::physics::impl
{

#if defined(__APPLE__)
class OffscreenRenderContext final : public IRenderContext
{
public:
    ~OffscreenRenderContext() override
    {
        if (context_) {
            if (CGLGetCurrentContext() == context_) {
                set_current(nullptr);
            }
            CGLReleaseContext(context_);
        }
    }

    bool open(std::string& error) override
    {
        const CGLPixelFormatAttribute attributes[] = {
            kCGLPFAAccelerated,
            kCGLPFAOpenGLProfile, static_cast<CGLPixelFormatAttribute>(kCGLOGLPVersion_Legacy),
            kCGLPFAColorSize, static_cast<CGLPixelFormatAttribute>(24),
            kCGLPFAAlphaSize, static_cast<CGLPixelFormatAttribute>(8),
            kCGLPFADepthSize, static_cast<CGLPixelFormatAttribute>(24),
            kCGLPFAStencilSize, static_cast<CGLPixelFormatAttribute>(8),
            static_cast<CGLPixelFormatAttribute>(0)
        };
        CGLPixelFormatObj format = nullptr;
        GLint count = 0;
        CGLError result = CGLChoosePixelFormat(attributes, &format, &count);
        if (!format && (result == kCGLNoError || result == kCGLBadPixelFormat)) {
            // Retry without the acceleration requirement.
            result = CGLChoosePixelFormat(attributes + 1, &format, &count);
        }
        if (result != kCGLNoError || !format) {
            if (format) {
                CGLReleasePixelFormat(format);
            }
            error = result == kCGLNoError ? "CGL found no suitable pixel format"
                                         : CGLErrorString(result);
            return false;
        }
        result = CGLCreateContext(format, nullptr, &context_);
        CGLReleasePixelFormat(format);
        if (result != kCGLNoError || !context_) {
            error = result == kCGLNoError ? "CGL created no context" : CGLErrorString(result);
            return false;
        }
        return true;
    }

    bool make_current(std::string& error) override
    {
        previous_ = CGLGetCurrentContext();
        const CGLError result = CGLSetCurrentContext(context_);
        if (result != kCGLNoError) {
            restore();
            error = CGLErrorString(result);
            return false;
        }
        return true;
    }

    void restore() noexcept override
    {
        set_current(previous_);
    }

private:
    static void set_current(CGLContextObj context) noexcept
    {
        const CGLError result = CGLSetCurrentContext(context);
        if (result != kCGLNoError) {
            std::fprintf(stderr, "CGLSetCurrentContext: %s\n", CGLErrorString(result));
        }
    }

    CGLContextObj context_ {nullptr};
    CGLContextObj previous_ {nullptr};
};

#elif defined(__linux__)
class OffscreenRenderContext final : public IRenderContext
{
public:
    ~OffscreenRenderContext() override
    {
        if (context_ != EGL_NO_CONTEXT) {
            if (eglGetCurrentContext() == context_) {
                eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            }
            eglDestroyContext(display_, context_);
        }
    }

    bool open(std::string& error) override
    {
        display_ = device_display(error);
        if (display_ == EGL_NO_DISPLAY) {
            return false;
        }
        const EGLint attributes[] = {
            EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
            EGL_DEPTH_SIZE, 24, EGL_STENCIL_SIZE, 8,
            EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
            EGL_NONE
        };
        EGLConfig config;
        EGLint count = 0;
        if (!eglChooseConfig(display_, attributes, &config, 1, &count)) {
            error = egl_error("eglChooseConfig");
            return false;
        }
        if (count == 0) {
            error = "EGL found no suitable OpenGL config";
            return false;
        }
        const EGLenum api = eglQueryAPI();
        if (!eglBindAPI(EGL_OPENGL_API)) {
            error = egl_error("eglBindAPI");
            return false;
        }
        context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, nullptr);
        const EGLint result = context_ == EGL_NO_CONTEXT ? eglGetError() : EGL_SUCCESS;
        if (!eglBindAPI(api)) {
            error = egl_error("eglBindAPI while restoring the caller's API");
            return false;
        }
        if (context_ == EGL_NO_CONTEXT) {
            error = "eglCreateContext failed (EGL error " + std::to_string(result) + ")";
            return false;
        }
        return true;
    }

    bool make_current(std::string& error) override
    {
        previous_api_ = eglQueryAPI();
        previous_display_ = eglGetCurrentDisplay();
        previous_draw_ = eglGetCurrentSurface(EGL_DRAW);
        previous_read_ = eglGetCurrentSurface(EGL_READ);
        previous_context_ = eglGetCurrentContext();
        if (!eglBindAPI(EGL_OPENGL_API)) {
            error = egl_error("eglBindAPI");
            return false;
        }
        if (!eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_)) {
            const EGLint result = eglGetError();
            eglBindAPI(previous_api_);
            error = "eglMakeCurrent failed (EGL error " + std::to_string(result) + ")";
            return false;
        }
        return true;
    }

    void restore() noexcept override
    {
        if (previous_context_ == EGL_NO_CONTEXT || previous_api_ != EGL_OPENGL_API) {
            eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        }
        eglBindAPI(previous_api_);
        if (previous_context_ != EGL_NO_CONTEXT) {
            eglMakeCurrent(previous_display_, previous_draw_, previous_read_, previous_context_);
        }
    }

private:
    static std::string egl_error(const char* operation)
    {
        return std::string(operation) + " failed (EGL error " + std::to_string(eglGetError()) + ")";
    }

    static EGLDisplay device_display(std::string& error)
    {
        // Keep the first working display for the process lifetime. Terminating
        // it would destroy other users' contexts on that display.
        static std::mutex mutex;
        static EGLDisplay display = EGL_NO_DISPLAY;
        std::lock_guard<std::mutex> lock(mutex);
        if (display != EGL_NO_DISPLAY) {
            return display;
        }
        const auto query = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(
            eglGetProcAddress("eglQueryDevicesEXT"));
        const auto get_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
            eglGetProcAddress("eglGetPlatformDisplayEXT"));
        if (!query || !get_display) {
            error = "EGL device enumeration or platform display extension is unavailable";
            return EGL_NO_DISPLAY;
        }
        EGLint count = 0;
        if (!query(0, nullptr, &count)) {
            error = egl_error("eglQueryDevicesEXT");
            return EGL_NO_DISPLAY;
        }
        if (count == 0) {
            error = "EGL found no devices";
            return EGL_NO_DISPLAY;
        }
        std::vector<EGLDeviceEXT> devices(count);
        if (!query(count, devices.data(), &count)) {
            error = egl_error("eglQueryDevicesEXT");
            return EGL_NO_DISPLAY;
        }
        for (EGLint i = 0; i < count; ++i) {
            const EGLDisplay candidate = get_display(EGL_PLATFORM_DEVICE_EXT, devices[i], nullptr);
            if (candidate == EGL_NO_DISPLAY) {
                error = egl_error("eglGetPlatformDisplayEXT");
            } else if (!eglInitialize(candidate, nullptr, nullptr)) {
                error = egl_error("eglInitialize");
            } else {
                display = candidate;
                break;
            }
        }
        return display;
    }

    EGLDisplay display_ {EGL_NO_DISPLAY};
    EGLContext context_ {EGL_NO_CONTEXT};
    EGLenum previous_api_ {EGL_OPENGL_API};
    EGLDisplay previous_display_ {EGL_NO_DISPLAY};
    EGLSurface previous_draw_ {EGL_NO_SURFACE};
    EGLSurface previous_read_ {EGL_NO_SURFACE};
    EGLContext previous_context_ {EGL_NO_CONTEXT};
};
#endif

}  // namespace hako::robots::physics::impl
