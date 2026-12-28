#include "viewer/mujoco_viewer.hpp"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>

namespace
{
void Expect(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

bool Click(DoubleClick& gesture, double time, double x = 0, double y = 0)
{
    gesture.Press(time, x, y, false);
    return gesture.Release(time + 0.01, x, y, false);
}

bool Pair(double gap, double duration, double separation, double first_travel, double second_travel)
{
    DoubleClick gesture;
    gesture.Press(0, 0, 0, false);
    gesture.Move(first_travel, 0);
    Expect(!gesture.Release(0.01, first_travel, 0, false), "first release");
    gesture.Press(gap, separation, 0, false);
    gesture.Move(separation, second_travel);
    return gesture.Release(gap + duration, separation, second_travel, false);
}

void TestLimits()
{
    Expect(Pair(0.399, 0.399, 4.999, 4.999, 4.999), "inside limits");
    Expect(Pair(0.4, 0.4, 5, 5, 5), "inclusive limits");
    Expect(!Pair(0.401, 0.01, 0, 0, 0), "late second press");
    Expect(!Pair(0.1, 0.401, 0, 0, 0), "slow second click");
    Expect(!Pair(0.1, 0.01, 5.001, 0, 0), "distant second press");
    Expect(!Pair(0.1, 0.01, 0, 5.001, 0), "first click travel");
    Expect(!Pair(0.1, 0.01, 0, 0, 5.001), "second click travel");

    DoubleClick gesture;
    Expect(!Click(gesture, 0), "first click");
    Expect(Click(gesture, 0.1, 3, 4), "diagonal at limit");
    Expect(!Click(gesture, 0.2), "third click");
    Expect(Click(gesture, 0.3), "fourth click");
    Expect(!Click(gesture, 1), "new first click");
    Expect(!Click(gesture, 2), "slow pair");
    Expect(Click(gesture, 2.1), "restart from late press");
}

void TestCancellation()
{
    DoubleClick gesture;
    gesture.Press(0, 0, 0, false);
    gesture.Move(4, 4);
    gesture.Move(0, 0);
    Expect(!gesture.Release(0.01, 0, 0, false), "drag back");
    Expect(!Click(gesture, 0.1), "drag cannot start a pair");
    gesture.Press(0.2, 0, 0, false);
    gesture.Move(6, 0);
    Expect(!gesture.Release(0.21, 0, 0, false), "second drag back");
    Expect(!Click(gesture, 0.3), "after drag");
    gesture.Cancel();
    Expect(!Click(gesture, 0.4), "other button between clicks");
    gesture.Press(0.5, 0, 0, false);
    gesture.Cancel();
    Expect(!gesture.Release(0.51, 0, 0, false), "other button during click");
    Expect(!Click(gesture, 0.6), "after cancellation");
    gesture.Press(0.7, 0, 0, true);
    Expect(!gesture.Release(0.71, 0, 0, false), "Ctrl at press");
    Expect(!Click(gesture, 0.8), "after Ctrl press");
    gesture.Press(0.9, 0, 0, false);
    Expect(!gesture.Release(0.91, 0, 0, true), "Ctrl at release");
    Expect(!Click(gesture, 1), "after Ctrl release");
    gesture.Press(1.1, 0, 0, false);
    Expect(!gesture.Release(1.11, 0, 6, false), "release outside without move event");
}

constexpr char kXml[] = R"(
<mujoco>
  <worldbody>
    <camera name="top" pos="0 0 5" fovy="90"/>
    <camera name="sky" pos="0 0 5" xyaxes="1 0 0 0 0 1" fovy="90"/>
    <geom type="plane" size="10 10 0.1"/>
    <body name="box" pos="0 0 0.5">
      <geom type="box" size="1 1 0.5"/>
      <body name="child" pos="1.5 0.75 1">
        <geom type="box" size="0.25 0.25 0.5"/>
      </body>
    </body>
  </worldbody>
</mujoco>
)";

void TestPicking()
{
    char error[1024] {};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXMLString(kXml, nullptr, error, sizeof(error)), mj_deleteSpec);
    Expect(spec != nullptr, error);
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_compile(spec.get(), nullptr), mj_deleteModel);
    Expect(model != nullptr, "compile model");
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    Expect(data != nullptr, "create data");
    mj_forward(model.get(), data.get());

    mjvOption option {};
    mjv_defaultOption(&option);
    mjvCamera camera {};
    mjv_defaultCamera(&camera);
    camera.type = mjCAMERA_FIXED;
    mjvScene scene {};
    mjv_defaultScene(&scene);
    mjv_makeScene(model.get(), &scene, 32);
    const auto draw = [&](const char* name) {
        camera.fixedcamid = mj_name2id(model.get(), mjOBJ_CAMERA, name);
        mjv_updateScene(model.get(), data.get(), &option, nullptr, &camera, mjCAT_ALL, &scene);
    };
    const auto pick = [&](double x, double y, mjtNum point[3]) {
        return PickViewerPoint(model.get(), data.get(), option, scene, 2.0, x, y, point);
    };
    const auto check = [&](double x, double y, int body, const mjtNum (&expected)[3]) {
        mjtNum point[3] {};
        Expect(pick(x, y, point) == body, "picked body");
        Expect(mju_dist3(point, expected) <= 0.001, "world point within 1 mm");
    };

    // At 90 degrees the half-height at each surface equals its distance from the camera.
    draw("top");
    check(0.5, 0.5, mj_name2id(model.get(), mjOBJ_BODY, "box"), {0, 0, 1});
    check(0.625, 0.625, mj_name2id(model.get(), mjOBJ_BODY, "child"), {1.5, 0.75, 2});
    check(0.4, 0.6, 0, {-2, 1, 0});

    std::mutex mutex;
    int calls = 0;
    const ViewerPickCallback callback = [&](int body, const mjtNum point[3]) {
        std::unique_lock<std::mutex> lock(mutex, std::try_to_lock);
        Expect(lock.owns_lock(), "callback must run outside the viewer mutex");
        Expect(body == 0, "floor body");
        const mjtNum expected[3] {-2, 1, 0};
        Expect(mju_dist3(point, expected) <= 0.001, "window coordinates");
        ++calls;
    };
    PickViewerWindowPoint(model.get(), data.get(), option, scene, mutex, callback, 800, 400, 320, 160);
    Expect(calls == 1, "floor callback");
    PickViewerWindowPoint(model.get(), data.get(), option, scene, mutex, callback, 0, 400, 0, 160);
    draw("sky");
    mjtNum point[3] {};
    Expect(pick(0.5, 0.75, point) == -1, "sky");
    PickViewerWindowPoint(model.get(), data.get(), option, scene, mutex, callback, 800, 400, 400, 100);
    Expect(calls == 1, "no callback for empty window or sky");
    mjv_freeScene(&scene);
}
}

int main()
{
    try {
        TestLimits();
        TestCancellation();
        TestPicking();
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return EXIT_FAILURE;
    }
    std::cout << "viewer_pick_test passed" << std::endl;
    return EXIT_SUCCESS;
}
