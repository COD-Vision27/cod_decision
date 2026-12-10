#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace cod_serial {

// AA 55 + command1/2/3（各 1 字节）+ 前 5 字节累加和的低 8 位。
inline std::array<uint8_t, 6> encodeSerialCommand(
    uint8_t command1, uint8_t command2, uint8_t command3) {
    std::array<uint8_t, 6> frame{0xAA, 0x55, command1, command2, command3, 0};
    for (std::size_t i = 0; i < frame.size() - 1; ++i) {
        frame.back() = static_cast<uint8_t>(frame.back() + frame[i]);
    }
    return frame;
}

}  // namespace cod_serial
