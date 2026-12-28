// Sends joint and body PDUs over local UDP to PduPositions. Needs no display.
#include "viewer/pdu_positions.hpp"

#include <nlohmann/json.hpp>

#define hako_convert_pdu2cpp_array_string_varray hako_convert_pdu2ros_array_string_varray
#define hako_convert_cpp2pdu_array_string_varray hako_convert_ros2pdu_array_string_varray
#include "sensor_msgs/pdu_cpptype_conv_JointState.hpp"
#include "sensor_msgs/pdu_cpptype_conv_MultiDOFJointState.hpp"
#undef hako_convert_pdu2cpp_array_string_varray
#undef hako_convert_cpp2pdu_array_string_varray

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
namespace fs = std::filesystem;
using hako::robots::viewer::PduPositions;
using Json = nlohmann::json;
using Bytes = std::vector<std::byte>;

const char* kXml = R"(
<mujoco>
  <worldbody>
    <body name="base" pos="0 0 1">
      <freejoint name="base_free"/>
      <geom type="box" size="0.1 0.1 0.1"/>
      <body name="wheel" pos="0 0.2 0">
        <joint name="left_hinge" type="hinge" axis="0 1 0"/>
        <geom type="cylinder" size="0.05 0.01"/>
      </body>
    </body>
  </worldbody>
</mujoco>
)";

void Expect(bool condition, const std::string& message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template<class Converter, class Message>
Bytes Encode(Message message)
{
    std::vector<char> buffer(1024);
    const int size = Converter().cpp2pdu(message, buffer.data(), static_cast<int>(buffer.size()));
    Expect(size > 0, "encode the message");
    Bytes bytes(size);
    std::memcpy(bytes.data(), buffer.data(), bytes.size());
    return bytes;
}

Bytes Joints(std::vector<std::string> names, std::vector<double> positions)
{
    HakoCpp_JointState message {};
    message.name = std::move(names);
    message.position = std::move(positions);
    return Encode<hako::pdu::msgs::sensor_msgs::JointState>(message);
}

Bytes Body(double x, double qw)
{
    HakoCpp_MultiDOFJointState message {};
    message.joint_names = {"base"};
    message.transforms.resize(1);
    message.transforms[0].translation = {x, 2.0, 3.0};
    message.transforms[0].rotation = {0.0, 0.0, 0.0, qw};
    return Encode<hako::pdu::msgs::sensor_msgs::MultiDOFJointState>(message);
}

class Files
{
public:
    Files()
    {
        const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
        directory_ = fs::temp_directory_path() / ("hakoniwa-pdu-positions-" + std::to_string(now));
        fs::create_directories(directory_);
        const int port = 40000 + static_cast<int>(now / 1000 % 20000);
        std::ofstream(directory_ / "model.xml") << kXml;
        write("types.json", {{{"channel_id", 1}, {"name", "joints"}, {"type", "sensor_msgs/JointState"}, {"pdu_size", 1024}},
                             {{"channel_id", 2}, {"name", "pose"}, {"type", "sensor_msgs/MultiDOFJointState"}, {"pdu_size", 1024}}});
        write("pdu.json", {{"paths", {{{"id", "r"}, {"path", "types.json"}}}},
                           {"robots", {{{"name", "r"}, {"pdutypes_id", "r"}}}}});
        write("cache.json", {{"type", "buffer"}, {"name", "state"}, {"store", {{"mode", "latest"}}}});
        write("queue.json", {{"type", "buffer"}, {"name", "state"}, {"store", {{"mode", "queue"}, {"depth", 4}}}});
        write("in.json", {{"protocol", "udp"}, {"name", "in"}, {"direction", "in"},
                          {"local", {{"address", "127.0.0.1"}, {"port", port}}}});
        write("out.json", {{"protocol", "udp"}, {"name", "out"}, {"direction", "out"},
                           {"remote", {{"address", "127.0.0.1"}, {"port", port}}}});
        for (const auto& [name, cache, comm] : {std::tuple {"receiver.json", "cache.json", "in.json"},
                                                {"queued.json", "queue.json", "in.json"},
                                                {"sender.json", "cache.json", "out.json"}}) {
            write(name, {{"name", name}, {"pdu_def_path", "pdu.json"}, {"cache", cache}, {"comm", comm}});
        }
    }

    ~Files()
    {
        std::error_code error;
        fs::remove_all(directory_, error);
    }

    std::string write(const std::string& name, const Json& json) const
    {
        const auto path = directory_ / name;
        std::ofstream(path) << json;
        return path.string();
    }

    std::string path(const std::string& name) const { return (directory_ / name).string(); }

private:
    fs::path directory_;
};

// The format shown in README.md.
Json Config()
{
    return {{"model", "model.xml"}, {"endpoint", "receiver.json"},
            {"joint_states", {{{"robot", "r"}, {"pdu", "joints"}, {"joints", {{"wheel", "left_hinge"}}}}}},
            {"body_poses", {{{"robot", "r"}, {"pdu", "pose"}, {"bodies", {{"base", "base_free"}}}}}}};
}

void CheckMessages(const Files& files)
{
    PduPositions positions(files.write("window.json", Config()));
    hakoniwa::pdu::Endpoint sender("sender", HAKO_PDU_ENDPOINT_DIRECTION_OUT);
    Expect(sender.open(files.path("sender.json")) == HAKO_PDU_ERR_OK && sender.start() == HAKO_PDU_ERR_OK,
           "start the sender");
    const auto deliver = [&](int channel, const Bytes& bytes, const std::string& name) {
        Expect(sender.send(hakoniwa::pdu::PduResolvedKey {"r", channel}, bytes) == HAKO_PDU_ERR_OK, "send " + name);
        for (int i = 0; i < 200; ++i) {
            if (positions.update()) {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        throw std::runtime_error("nothing received: " + name);
    };
    const auto* qpos = positions.data()->qpos;
    const int body = mj_name2id(positions.model(), mjOBJ_BODY, "base");
    Expect(!positions.update() && qpos[2] == 1.0 && qpos[7] == 0.0, "initial state");

    deliver(1, Joints({"unknown", "wheel"}, {9.0, 0.5}), "joints");
    Expect(qpos[7] == 0.5 && qpos[0] == 0.0, "only the mapped joint moves");
    deliver(2, Body(4.0, 1.0), "pose");
    Expect(qpos[0] == 4.0 && qpos[1] == 2.0 && qpos[2] == 3.0 && qpos[3] == 1.0 && qpos[7] == 0.5, "the body moves");
    Expect(positions.data()->xpos[3 * body] == 4.0 && positions.data()->time == 0.0,
           "kinematics follow without a simulation step");

    // Bad values and malformed arrays leave the last good state.
    deliver(1, Joints({"wheel"}, {std::numeric_limits<double>::quiet_NaN()}), "NaN joint");
    deliver(2, Body(std::numeric_limits<double>::infinity(), 1.0), "infinite pose");
    deliver(2, Body(5.0, 0.0), "zero quaternion");
    deliver(1, Joints({"wheel"}, {}), "name without a position");
    auto broken = Joints({"wheel"}, {0.7});
    Hako_JointState wire;
    std::memcpy(&wire, broken.data() + HAKO_PDU_META_DATA_SIZE(), sizeof(wire));
    wire._name_len = wire._position_len = 1000000;
    std::memcpy(broken.data() + HAKO_PDU_META_DATA_SIZE(), &wire, sizeof(wire));
    deliver(1, broken, "array longer than the PDU");
    Expect(qpos[0] == 4.0 && qpos[3] == 1.0 && qpos[7] == 0.5, "bad messages change nothing");
    deliver(1, Joints({"wheel"}, {0.7}), "joints after bad messages");
    Expect(qpos[7] == 0.7, "a good message still arrives");
    sender.stop();
    sender.close();
}

void CheckConfigErrors(const Files& files)
{
    const auto rejects = [&](const std::string& reason, auto change) {
        auto config = Config();
        change(config);
        const auto path = files.write("bad.json", config);
        try {
            PduPositions positions(path);
        } catch (const std::invalid_argument& e) {
            const std::string message = e.what();
            Expect(message.find("bad.json") != std::string::npos && message.find(reason) != std::string::npos,
                   "expected \"" + reason + "\" in: " + message);
            return;
        }
        throw std::runtime_error("accepted a config with: " + reason);
    };
    rejects("unknown key", [](Json& c) { c["extra"] = 1; });
    rejects("missing file", [](Json& c) { c["model"] = "none.xml"; });
    rejects("body_poses", [](Json& c) { c.erase("body_poses"); });
    rejects("latest cache", [](Json& c) { c["endpoint"] = "queued.json"; });
    rejects("invalid receiver channel", [](Json& c) { c["joint_states"][0]["pdu"] = "pose"; });
    rejects("none", [](Json& c) { c["joint_states"][0]["joints"]["wheel"] = "none"; });
    rejects("base_free", [](Json& c) { c["joint_states"][0]["joints"]["wheel"] = "base_free"; });

    auto empty = Config();
    empty["joint_states"] = empty["body_poses"] = Json::array();
    PduPositions positions(files.write("empty.json", empty));
    Expect(!positions.update(), "empty groups are allowed");
}
}  // namespace

int main()
{
    try {
        const Files files;
        CheckMessages(files);
        CheckConfigErrors(files);
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    std::cout << "pdu_positions_test: OK\n";
    return 0;
}
