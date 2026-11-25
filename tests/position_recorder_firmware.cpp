#include "../firmware/position_recorder.hpp"
#include <cassert>

int main() {
    static PositionRecorderBuffer recorder;
    recorder.arm(UINT32_MAX - 39, 40);
    recorder.sample(UINT32_MAX, 123, 2.0f, 0.25f);
    recorder.sample(0, -3, 0.5f, -0.25f);
    recorder.sample(40, 10, 1.0f, 0.25f);
    recorder.freeze();
    assert(recorder.first_tick == 0);
    assert(recorder.length == 2);
    assert(recorder.word(0) == UINT32_MAX - 2);
    assert(recorder.word(1) == 0x3f000000);
    assert(recorder.word(2) == 0xbe800000);
    assert(recorder.word(6) == 0);
    assert(!recorder.missed && !recorder.overflow);

    recorder.arm(0, 40);
    recorder.sample(41, 0, 0, 0);
    assert(recorder.missed && !recorder.overflow && recorder.length == 0);

    recorder.arm(0, 40);
    for (uint32_t i = 1; i <= recorder.capacity; ++i)
        recorder.sample(i * 40, 0, 0, 0);
    assert(recorder.length == recorder.capacity && !recorder.overflow);
    recorder.sample((recorder.capacity + 1) * 40, 0, 0, 0);
    assert(recorder.overflow && !recorder.missed && recorder.length == recorder.capacity);
}
