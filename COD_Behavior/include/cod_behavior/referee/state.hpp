#pragma once

#include <rm_interfaces/msg/judge_system_data.hpp>
#include <chrono>
#include <optional>

namespace cod_behavior {
class RefereeState {
public:
    using Clock = std::chrono::steady_clock;
    using Data = rm_interfaces::msg::JudgeSystemData;

    explicit RefereeState(double timeout_sec);
    void receive(const Data &data, Clock::time_point now);
    std::optional<Data> current(Clock::time_point now) const;

private:
    std::chrono::duration<double> timeout_;
    Clock::time_point received_at_;
    std::optional<Data> data_;
};

constexpr bool needsRecovery(float hp) { return hp < 210; }
constexpr bool recovered(float hp) { return hp >= 350; }
}  // namespace cod_behavior
