#pragma once

#include <cstdint>
#include <cstring>

// The firmware calls these methods in short critical sections. USB reads only frozen data.
class PositionRecorderBuffer {
public:
    static constexpr uint32_t capacity = 6000;
    uint32_t length = 0;
    uint32_t first_tick = 0;
    bool overflow = false;
    bool missed = false;

    void arm(uint32_t tick, uint32_t stride) {
        length = 0;
        first_tick = 0;
        overflow = missed = false;
        stride_ = stride;
        next_tick_ = tick + stride;
        armed_ = true;
    }

    void freeze() { armed_ = false; }

    void sample(uint32_t tick, int32_t count, float commanded, float measured) {
        if (!armed_ || tick - next_tick_ >= 0x80000000u)
            return;
        if (tick != next_tick_) {
            missed = true;
            freeze();
            return;
        }
        if (length == capacity) {
            overflow = true;
            freeze();
            return;
        }
        if (length == 0)
            first_tick = tick;
        auto& frame = frames_[length++];
        frame[0] = static_cast<uint32_t>(count);
        std::memcpy(&frame[1], &commanded, sizeof(commanded));
        std::memcpy(&frame[2], &measured, sizeof(measured));
        next_tick_ += stride_;
    }

    uint32_t word(uint32_t index) const {
        return !armed_ && index < length * 3 ? frames_[index / 3][index % 3] : 0;
    }

private:
    static_assert(sizeof(float) == sizeof(uint32_t), "recorder requires 32-bit float");
    uint32_t frames_[capacity][3];
    uint32_t stride_ = 0;
    uint32_t next_tick_ = 0;
    bool armed_ = false;
};
