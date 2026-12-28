// All world and graphics operations run on worker threads.
#include "physics/physics_impl.hpp"

#include <algorithm>
#include <barrier>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <future>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace
{
namespace sa = hakoniwa::sensor_adapter;
using hako::robots::physics::IWorld;
using hako::robots::physics::impl::WorldImpl;

const char* kPath = "offscreen_renderer_test_model.xml";
const char* kOtherPath = "offscreen_renderer_test_other.xml";
const char* kXml = R"(
<mujoco>
  <visual>
    <global offwidth="64" offheight="64"/>
    <headlight active="0"/>
  </visual>
  <worldbody>
    <light type="directional" pos="0 0 5" dir="0 0 -1" castshadow="false"
           ambient="1 1 1" diffuse="0 0 0" specular="0 0 0"/>
    <geom type="plane" size="10 10 0.1" rgba="1 1 1 1"/>
    <geom type="box" pos="2 0 0.005" size="1.6 0.14 0.005" rgba="0 0 0 1"/>
    <geom type="box" pos="3 0 1.4" size="0.1 0.5 0.2" rgba="1 0 0 1"/>
  </worldbody>
</mujoco>
)";

void Expect(bool condition, const std::string& message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::unique_ptr<IWorld> MakeWorld()
{
    auto world = std::make_unique<WorldImpl>();
    world->loadModel(kPath);
    return world;
}

struct Image
{
    std::vector<std::uint8_t> rgb;
    std::vector<float> depth;

    bool operator==(const Image& other) const
    {
        return rgb == other.rgb && depth.size() == other.depth.size()
            && std::memcmp(depth.data(), other.depth.data(), depth.size() * sizeof(float)) == 0;
    }
};

sa::RenderRequest Request(Image& image, unsigned w, unsigned h)
{
    sa::RenderRequest r {};
    r.camera_name = "front";
    r.pose.position_world = {0.0, 0.0, 1.0};
    r.pose.orientation_world_to_sensor = {1.0, 0.0, 0.0, 0.0};
    const double f = 0.5 * w / std::tan(0.5);
    r.camera = {w, h, f, f, (w - 1) * 0.5, (h - 1) * 0.5, 0.05, 50.0};
    r.outputs = sa::kRenderRgb | sa::kRenderDepth;
    image.rgb.resize(w * h * 3);
    image.depth.resize(w * h);
    r.rgb = {image.rgb.data(), image.rgb.size()};
    r.depth = {image.depth.data(), image.depth.size() * sizeof(float)};
    return r;
}

void Draw(sa::IImageRenderer& renderer, const sa::RenderRequest& request)
{
    sa::RenderStatus status {};
    const bool ok = renderer.render(&request, 1, &status);
    Expect(ok && status.ok, "render: " + status.error);
}

void CheckScene(sa::IImageRenderer& renderer)
{
    Image image;
    const auto request = Request(image, 32, 24);
    Draw(renderer, request);
    const auto* white = &image.rgb[(23 * 32 + 8) * 3];
    const auto* black = &image.rgb[(23 * 32 + 16) * 3];
    const auto* red = &image.rgb[(9 * 32 + 16) * 3];
    Expect(white[0] > 180 && white[1] > 180 && white[2] > 180, "white floor");
    Expect(black[0] < 40 && black[1] < 40 && black[2] < 40, "black line");
    Expect(red[0] > 180 && red[1] < 40 && red[2] < 40, "red box");
    Expect(std::fabs(image.depth[9 * 32 + 16] - 2.9) < 2e-3, "box depth");

    const auto caps = renderer.capabilities();
    Expect(caps.outputs == request.outputs && !caps.lens_distortion && !caps.non_square_pixels,
           "renderer capabilities");
    sa::RenderStatus status {};
    Expect(renderer.render(nullptr, 0, nullptr), "empty batch");
    Expect(!renderer.render(nullptr, 1, &status) && !renderer.render(&request, 1, nullptr),
           "null arguments");

    std::fill(image.rgb.begin(), image.rgb.end(), 33);
    std::fill(image.depth.begin(), image.depth.end(), -1.0F);
    const Image before = image;
    for (bool rgb : {true, false}) {
        auto small = request;
        --(rgb ? small.rgb.capacity : small.depth.capacity);
        Expect(!renderer.render(&small, 1, &status) && !status.ok && !status.error.empty(),
               "short destination fails");
        Expect(image == before, "short destination leaves both buffers intact");
    }
}

constexpr int kFrames = 256;
using Images = std::vector<Image>;

void DrawPoses(IWorld& world, Images& images, unsigned seed, int count)
{
    auto renderer = world.createOffscreenImageRenderer();
    Expect(renderer && renderer == world.createOffscreenImageRenderer(), "one renderer per world");
    std::mt19937 random(seed);
    std::uniform_real_distribution<double> offset(-0.15, 0.15);
    for (int i = 0; i < count; ++i) {
        const bool small = i % 2 == 0;
        auto request = Request(images.emplace_back(), small ? 8 : 32, small ? 8 : 24);
        request.pose.position_world = {offset(random), offset(random), 1.0 + offset(random)};
        const double half_yaw = offset(random) * 0.5;
        request.pose.orientation_world_to_sensor = {std::cos(half_yaw), 0, 0, std::sin(half_yaw)};
        Draw(*renderer, request);
    }
}

Images Run(unsigned seed)
{
    auto world = MakeWorld();
    Images images;
    DrawPoses(*world, images, seed, kFrames / 2);
    DrawPoses(*world, images, seed + 1, kFrames / 2);
    return images;
}

void CheckThreads()
{
    const auto first = Run(42);
    Expect(Run(42) == first && Run(42) == first, "three fresh worlds match");
    for (int size = 0; size < 2; ++size) {
        bool varied = false;
        for (int i = size + 2; i < kFrames; i += 2) {
            varied |= first[i].rgb != first[size].rgb;
        }
        Expect(varied, "colour changes with the pose at each size");
    }

    // Keep each thread alive until the next one finishes, including destruction.
    auto world = MakeWorld();
    Images moved;
    std::async(std::launch::async, [&] {
        DrawPoses(*world, moved, 42, kFrames / 2);
        std::async(std::launch::async, [&] {
            DrawPoses(*world, moved, 43, kFrames / 2);
            std::async(std::launch::async, [&] { world.reset(); }).get();
        }).get();
    }).get();
    Expect(moved == first, "four-thread handoff matches the single-thread run");

    const auto second = Run(100);
    std::barrier start(2);
    auto parallel = [&](unsigned seed) {
        start.arrive_and_wait();
        return Run(seed);
    };
    auto a = std::async(std::launch::async, parallel, 42);
    auto b = std::async(std::launch::async, parallel, 100);
    Expect(a.get() == first && b.get() == second, "concurrent worlds match their single runs");
}

void CheckLifetime()
{
    for (int i = 0; i < 20; ++i) {
        auto world = MakeWorld();
        auto renderer = world->createOffscreenImageRenderer();
        Expect(renderer != nullptr, "renderer available");
        if (i == 0) {
            CheckScene(*renderer);
            world->loadModel(kOtherPath);
            auto next = world->createOffscreenImageRenderer();
            Expect(next && next != renderer, "reloading gives a new renderer");
            renderer = next;
        }
        Image image;
        Draw(*renderer, Request(image, 8, 8));
    }
}

template<class Check>
void CheckRestoration(Check check)
{
    auto world = MakeWorld();
    auto renderer = world->createOffscreenImageRenderer();
    Expect(renderer != nullptr, "renderer available");
    Image image;
    Draw(*renderer, Request(image, 8, 8));
    Expect(check(), "caller context restored after drawing");
    renderer.reset();
    world.reset();
    Expect(check(), "caller context restored after destruction");
}

void CheckCallerContext()
{
#if defined(__APPLE__)
    const CGLPixelFormatAttribute attributes[] = {static_cast<CGLPixelFormatAttribute>(0)};
    CGLPixelFormatObj format = nullptr;
    GLint count = 0;
    Expect(CGLChoosePixelFormat(attributes, &format, &count) == kCGLNoError && format,
           "caller pixel format");
    CGLContextObj caller = nullptr;
    const auto result = CGLCreateContext(format, nullptr, &caller);
    CGLReleasePixelFormat(format);
    Expect(result == kCGLNoError && caller, "caller context");
    Expect(CGLSetCurrentContext(caller) == kCGLNoError, "make caller current");
    CheckRestoration([&] { return CGLGetCurrentContext() == caller; });
    Expect(CGLSetCurrentContext(nullptr) == kCGLNoError, "release caller");
    CGLReleaseContext(caller);
#elif defined(__linux__)
    const auto query = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
    const auto get_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
        eglGetProcAddress("eglGetPlatformDisplayEXT"));
    EGLint count = 0;
    Expect(query && get_display && query(0, nullptr, &count) && count > 0, "caller devices");
    std::vector<EGLDeviceEXT> devices(count);
    Expect(query(count, devices.data(), &count), "list caller devices");
    EGLDisplay display = EGL_NO_DISPLAY;
    for (auto device : devices) {
        display = get_display(EGL_PLATFORM_DEVICE_EXT, device, nullptr);
        if (display != EGL_NO_DISPLAY && eglInitialize(display, nullptr, nullptr)) {
            break;
        }
        display = EGL_NO_DISPLAY;
    }
    Expect(display != EGL_NO_DISPLAY, "caller display");
    // Use a different API and distinct surfaces to check all the saved state.
    const EGLint attributes[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
                                 EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT, EGL_NONE};
    EGLConfig config;
    Expect(eglChooseConfig(display, attributes, &config, 1, &count) && count, "caller config");
    Expect(eglBindAPI(EGL_OPENGL_ES_API), "caller API");
    const EGLint version[] = {EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE};
    const auto caller = eglCreateContext(display, config, EGL_NO_CONTEXT, version);
    const EGLint size[] = {EGL_WIDTH, 8, EGL_HEIGHT, 8, EGL_NONE};
    const auto draw = eglCreatePbufferSurface(display, config, size);
    const auto read = eglCreatePbufferSurface(display, config, size);
    Expect(caller != EGL_NO_CONTEXT && draw != EGL_NO_SURFACE && read != EGL_NO_SURFACE,
           "caller context and surfaces");
    Expect(eglMakeCurrent(display, draw, read, caller), "make caller current");
    CheckRestoration([&] {
        return eglQueryAPI() == EGL_OPENGL_ES_API && eglGetCurrentDisplay() == display
            && eglGetCurrentContext() == caller && eglGetCurrentSurface(EGL_DRAW) == draw
            && eglGetCurrentSurface(EGL_READ) == read;
    });
    Expect(eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT), "release caller");
    Expect(eglDestroySurface(display, draw) && eglDestroySurface(display, read)
           && eglDestroyContext(display, caller), "destroy caller resources");
#endif
}

}  // namespace

int main()
{
    try {
        std::ofstream model(kPath);
        std::ofstream other(kOtherPath);
        model << kXml;
        other << R"(<mujoco><worldbody><geom type="sphere" size="1" pos="3 0 1"/></worldbody></mujoco>)";
        model.close();
        other.close();
        Expect(model.good() && other.good(), "write test models");
        std::async(std::launch::async, [] {
            CheckLifetime();
            CheckThreads();
            CheckCallerContext();
        }).get();
    } catch (const std::exception& e) {
        std::remove(kPath);
        std::remove(kOtherPath);
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    std::remove(kPath);
    std::remove(kOtherPath);
    std::cout << "offscreen_renderer_test: OK\n";
    return 0;
}
