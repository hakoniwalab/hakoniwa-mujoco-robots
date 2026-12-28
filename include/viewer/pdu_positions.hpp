#pragma once

#include "hakoniwa/pdu/endpoint.hpp"

#include <mujoco/mujoco.h>

#include <atomic>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace hako::robots::viewer {

class PduPositions {
public:
    explicit PduPositions(const std::string& path);
    ~PduPositions();

    mjModel* model() const { return model_.get(); }
    mjData* data() const { return data_.get(); }
    bool update();

private:
    struct Channel {
        hakoniwa::pdu::PduResolvedKey key;
        std::vector<std::byte> buffer;
        std::unordered_map<std::string, int> addresses;
        bool free_joints {};
        std::atomic_bool pending {};
    };

    Channel& channel(const std::string& robot, const std::string& name, bool free_joints);
    int address(const std::string& joint, bool free_joint) const;

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_ {nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_ {nullptr, mj_deleteData};
    std::deque<Channel> channels_;
    hakoniwa::pdu::Endpoint endpoint_ {"window", HAKO_PDU_ENDPOINT_DIRECTION_IN};
};

} // namespace hako::robots::viewer
