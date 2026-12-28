#include "viewer/pdu_positions.hpp"
#include "viewer/mujoco_viewer.hpp"

#include <algorithm>
#include <iostream>
#include <mutex>

int main(int argc, char** argv)
{
    if (argc != 2 || !*argv[1]) {
        std::cerr << "Usage: hakoniwa-robot-window <window.json>\n";
        return 1;
    }
    try {
        hako::robots::viewer::PduPositions positions(argv[1]);
        auto* model = positions.model();
        auto* data = positions.data();
        bool running = true;
        std::mutex mutex;
        MujocoRenderRuntime viewer(model, data, running, mutex);
        viewer.SetPreRenderCallback([&] { positions.update(); });
        viewer.Run();
        return 0;
    } catch (const std::exception& e) {
        std::string error = e.what();
        std::replace(error.begin(), error.end(), '\n', ' ');
        std::cerr << "hakoniwa-robot-window: " << error << '\n';
        return 1;
    }
}
