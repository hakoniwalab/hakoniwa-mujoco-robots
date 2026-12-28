#include "viewer/pdu_positions.hpp"

#include <nlohmann/json.hpp>

#define hako_convert_pdu2cpp_array_string_varray hako_convert_pdu2ros_array_string_varray
#define hako_convert_cpp2pdu_array_string_varray hako_convert_ros2pdu_array_string_varray
#include "sensor_msgs/pdu_cpptype_conv_JointState.hpp"
#include "sensor_msgs/pdu_cpptype_conv_MultiDOFJointState.hpp"
#undef hako_convert_pdu2cpp_array_string_varray
#undef hako_convert_cpp2pdu_array_string_varray

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <span>
#include <stdexcept>

namespace hako::robots::viewer {
namespace {

namespace pdu = hakoniwa::pdu;
namespace fs = std::filesystem;
using Json = nlohmann::json;
using Addresses = std::unordered_map<std::string, int>;

mjModel* load_model(const std::string& path)
{
    auto extension = std::filesystem::path(path).extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
        [](unsigned char c) { return std::tolower(c); });
    char error[4096] {};
    auto* model = extension == ".mjb" ? mj_loadModel(path.c_str(), nullptr)
        : mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
    if (!model) {
        throw std::invalid_argument("failed to load model: " + path + " " + error);
    }
    return model;
}

Json read_json(const fs::path& path)
{
    std::ifstream file(path);
    if (!file) {
        throw std::invalid_argument("cannot open " + path.string());
    }
    try {
        return Json::parse(file);
    } catch (const Json::exception& e) {
        throw std::invalid_argument(path.string() + ": " + e.what());
    }
}

void check_keys(const Json& object, std::initializer_list<std::string_view> keys)
{
    if (!object.is_object()) {
        throw std::invalid_argument("expected an object");
    }
    for (const auto& [key, value] : object.items()) {
        if (std::ranges::find(keys, key) == keys.end()) {
            throw std::invalid_argument("unknown key " + key);
        }
    }
}

std::string required_string(const Json& value)
{
    if (!value.is_string() || value.get_ref<const std::string&>().empty()) {
        throw std::invalid_argument("expected a non-empty string");
    }
    return value.get<std::string>();
}

fs::path file_path(const fs::path& config, const Json& value)
{
    const auto path = (config.parent_path() / required_string(value)).lexically_normal();
    std::error_code error;
    if (!fs::is_regular_file(path, error)) {
        throw std::invalid_argument("missing file " + path.string());
    }
    return path;
}

void check_receiver(const fs::path& path)
{
    const auto config = read_json(path);
    try {
        const auto definition = file_path(path, config.at("pdu_def_path"));
        for (const auto& entry : read_json(definition).at("paths").get<Json::array_t>()) {
            file_path(definition, entry.at("path"));
        }
        file_path(path, config.at("comm"));
        pdu::CacheConfig cache;
        const auto cache_path = file_path(path, config.at("cache"));
        if (pdu::load_cache_config(cache_path.string(), cache) != HAKO_PDU_ERR_OK
            || cache.mode != pdu::CacheMode::Latest || !config.value("recv_cache_write", true)) {
            throw std::invalid_argument("receiver requires a latest cache");
        }
    } catch (const Json::exception& e) {
        throw std::invalid_argument(path.string() + ": " + e.what());
    }
}

// The generated converters trust the array lengths and offsets in the PDU.
template<class T>
bool fits(size_t heap_size, int offset, int count)
{
    return offset >= 0 && count >= 0 && static_cast<size_t>(offset) <= heap_size
        && offset % alignof(T) == 0
        && static_cast<size_t>(count) <= (heap_size - offset) / sizeof(T);
}

bool valid(const Hako_JointState& msg, size_t size)
{
    return msg._name_len == msg._position_len
        && fits<Hako_cstring>(size, msg._name_off, msg._name_len)
        && fits<double>(size, msg._position_off, msg._position_len)
        && fits<double>(size, msg._velocity_off, msg._velocity_len)
        && fits<double>(size, msg._effort_off, msg._effort_len);
}

bool valid(const Hako_MultiDOFJointState& msg, size_t size)
{
    return msg._joint_names_len == msg._transforms_len
        && fits<Hako_cstring>(size, msg._joint_names_off, msg._joint_names_len)
        && fits<Hako_Transform>(size, msg._transforms_off, msg._transforms_len)
        && fits<Hako_Twist>(size, msg._twist_off, msg._twist_len)
        && fits<Hako_Wrench>(size, msg._wrench_off, msg._wrench_len);
}

template<class Wire, class Message, class Converter>
bool decode(std::span<std::byte> bytes, Message& message, Converter converter)
{
    constexpr auto base = HAKO_PDU_META_DATA_SIZE();
    constexpr auto heap = base + HAKO_ALIGN_SIZE(sizeof(Wire), HAKO_ALIGNMENT_SIZE);
    if (bytes.size() < heap
        || hako_pdu_classify_metadata(bytes.data(), bytes.size()) != HAKO_PDU_METADATA_VALID) {
        return false;
    }
    HakoPduMetaDataType meta;
    std::memcpy(&meta, bytes.data(), sizeof(meta));
    if (meta.base_off != base || meta.heap_off != heap || meta.total_size != bytes.size()) {
        return false;
    }
    Wire wire;
    std::memcpy(&wire, bytes.data() + base, sizeof(wire));
    return valid(wire, bytes.size() - heap)
        && converter(reinterpret_cast<char*>(bytes.data() + heap), wire, message) == 0;
}

void apply_joints(std::span<std::byte> bytes, const Addresses& addresses, mjtNum* qpos)
{
    HakoCpp_JointState msg;
    if (!decode<Hako_JointState>(bytes, msg, cpp_pdu2cpp_JointState)) {
        return;
    }
    for (size_t i = 0; i < msg.name.size(); ++i) {
        const auto joint = addresses.find(msg.name[i]);
        if (joint != addresses.end() && std::isfinite(msg.position[i])) {
            qpos[joint->second] = msg.position[i];
        }
    }
}

void apply_bodies(std::span<std::byte> bytes, const Addresses& addresses, mjtNum* qpos)
{
    HakoCpp_MultiDOFJointState msg;
    if (!decode<Hako_MultiDOFJointState>(bytes, msg, cpp_pdu2cpp_MultiDOFJointState)) {
        return;
    }
    for (size_t i = 0; i < msg.joint_names.size(); ++i) {
        const auto joint = addresses.find(msg.joint_names[i]);
        if (joint == addresses.end()) {
            continue;
        }
        const auto& p = msg.transforms[i].translation;
        const auto& q = msg.transforms[i].rotation;
        const mjtNum pose[] {p.x, p.y, p.z, q.w, q.x, q.y, q.z};
        if (std::all_of(std::begin(pose), std::end(pose), [](double v) { return std::isfinite(v); })
            && mju_norm(pose + 3, 4) > 0) {
            mju_copy(qpos + joint->second, pose, 7);
        }
    }
}

} // namespace

PduPositions::PduPositions(const std::string& path)
{
    try {
        const auto config = read_json(path);
        check_keys(config, {"model", "endpoint", "joint_states", "body_poses"});
        const auto model_path = file_path(path, config.at("model"));
        const auto endpoint_path = file_path(path, config.at("endpoint"));
        check_receiver(endpoint_path);
        model_.reset(load_model(model_path.string()));
        data_.reset(mj_makeData(model()));
        if (!data()) {
            throw std::runtime_error("failed to allocate data for " + model_path.string());
        }
        if (endpoint_.open(endpoint_path.string()) != HAKO_PDU_ERR_OK) {
            throw std::invalid_argument("cannot open endpoint " + endpoint_path.string());
        }
        auto bind = [&](const char* group, const char* names, bool free_joints) {
            const auto& entries = config.at(group);
            if (!entries.is_array()) {
                throw std::invalid_argument(std::string(group) + " must be an array");
            }
            for (const auto& entry : entries) {
                check_keys(entry, {"robot", "pdu", names});
                auto& input = channel(required_string(entry.at("robot")),
                    required_string(entry.at("pdu")), free_joints);
                const auto& mappings = entry.at(names);
                if (!mappings.is_object()) {
                    throw std::invalid_argument(std::string(names) + " must be an object");
                }
                for (const auto& [name, joint] : mappings.items()) {
                    if (name.empty()) {
                        throw std::invalid_argument("empty PDU name");
                    }
                    input.addresses.emplace(name, address(required_string(joint), free_joints));
                }
            }
        };
        bind("joint_states", "joints", false);
        bind("body_poses", "bodies", true);
        if (endpoint_.start() != HAKO_PDU_ERR_OK) {
            throw std::runtime_error("cannot start endpoint " + endpoint_path.string());
        }
    } catch (const std::exception& e) {
        endpoint_.stop();
        endpoint_.close();
        throw std::invalid_argument(path + ": " + e.what());
    }
}

PduPositions::~PduPositions()
{
    endpoint_.stop();
    endpoint_.close();
}

PduPositions::Channel& PduPositions::channel(const std::string& robot, const std::string& name, bool free_joints)
{
    pdu::PduDef def;
    const auto* type = free_joints ? "sensor_msgs/MultiDOFJointState" : "sensor_msgs/JointState";
    const auto definition = endpoint_.get_pdu_definition();
    if (!definition || !definition->resolve(robot, name, def) || def.type != type || !def.pdu_size) {
        throw std::invalid_argument("invalid receiver channel: " + robot + "/" + name);
    }
    auto& input = channels_.emplace_back();
    input.key = {robot, def.channel_id};
    input.buffer.resize(def.pdu_size);
    input.free_joints = free_joints;
    // The Endpoint thread signals availability. Only the render thread writes qpos.
    endpoint_.subscribe_on_recv_callback(input.key, [&input](auto&, auto) { input.pending = true; });
    return input;
}

int PduPositions::address(const std::string& joint, bool free_joint) const
{
    const int id = mj_name2id(model(), mjOBJ_JOINT, joint.c_str());
    if (id >= 0) {
        const int type = model()->jnt_type[id];
        if (free_joint ? type == mjJNT_FREE : (type == mjJNT_HINGE || type == mjJNT_SLIDE)) {
            return model()->jnt_qposadr[id];
        }
    }
    throw std::invalid_argument("missing or incompatible MJCF joint: " + joint);
}

bool PduPositions::update()
{
    endpoint_.process_recv_events();
    bool received = false;
    for (auto& input : channels_) {
        size_t size = 0;
        if (!input.pending.exchange(false)
            || endpoint_.recv(input.key, input.buffer, size) != HAKO_PDU_ERR_OK
            || size > input.buffer.size()) {
            continue;
        }
        received = true;
        const auto bytes = std::span(input.buffer).first(size);
        if (input.free_joints) {
            apply_bodies(bytes, input.addresses, data()->qpos);
        } else {
            apply_joints(bytes, input.addresses, data()->qpos);
        }
    }
    // Refresh the viewer without advancing the simulation.
    mj_kinematics(model(), data());
    mj_comPos(model(), data());
    mj_camlight(model(), data());
    mj_flex(model(), data());
    mj_tendon(model(), data());
    return received;
}

} // namespace hako::robots::viewer
