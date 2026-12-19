#include "cod_behavior/referee/state.hpp"

#include <cmath>
#include <stdexcept>

namespace cod_behavior {
RefereeState::RefereeState(double timeout_sec) : timeout_(timeout_sec) {
    if (!std::isfinite(timeout_sec) || timeout_sec <= 0.0) {
        throw std::invalid_argument("serial_data_timeout_sec must be finite and positive");
    }
}

void RefereeState::receive(const Data &data, Clock::time_point now) {
    data_ = data;
    received_at_ = now;
}

std::optional<RefereeState::Data> RefereeState::current(Clock::time_point now) const {
    if (!data_ || now - received_at_ > timeout_) return std::nullopt;
    return data_;
}
}  // namespace cod_behavior
