#include "board_imu_clock.hpp"

#include <cassert>
#include <iostream>

int main() {
    using Clock = lite3::BoardImuClock;
    using Status = Clock::Status;
    constexpr int64_t ms = 1'000'000;
    constexpr int64_t base = 1'000 * ms;
    Clock clock;
    int64_t latest = 0;
    for (uint32_t i = 0; i < 8'000; i += 5) {
        int64_t arrival = base + i * ms;
        if (i == 6'000)
            arrival += 5 * ms - 672; // Pair arrives in one burst.
        const auto result = clock.update(i, arrival, true);
        if (i < 4'000) {
            assert(result.stamp_ns == 0);
        } else {
            assert(result.stamp_ns > latest);
            if (latest)
                assert(std::abs(result.stamp_ns - latest - 5 * ms) <= 30'000);
            latest = result.stamp_ns;
        }
    }
    assert(clock.update(7'995, base + 7'996 * ms, true).status == Status::Dropped);
    assert(clock.update(7'985, base + 7'997 * ms, true).status == Status::Dropped);
    assert(clock.update(8'007, base + 8'007 * ms, true).stamp_ns - latest == 12 * ms);
    for (uint32_t i = 0; i <= 15; i += 5) {
        const auto result = clock.update(i, base + (8'025 + i) * ms, true);
        assert(result.stamp_ns == 0);
        assert(result.status == (i == 15 ? Status::Restart : Status::Dropped));
    }
    for (uint32_t i = 20; i < 4'015; i += 5)
        assert(clock.update(i, base + (8'025 + i) * ms, true).stamp_ns == 0);
    assert(clock.update(4'015, base + 12'040 * ms, true).stamp_ns > latest);

    Clock wrap;
    auto before_wrap = uint32_t{0xffffebff};
    for (uint32_t i = 0; i <= 5'120; i += 5)
        latest = wrap.update(before_wrap + i, base + i * ms, true).stamp_ns;
    const auto wrapped = wrap.update(before_wrap + 5'125, base + 5'125 * ms, true);
    assert(wrapped.status == Status::Wrap && wrapped.stamp_ns - latest == 5 * ms);
    std::cout << "Board IMU clock: burst, duplicate, late packet, long gap, restart and wrap passed\n";
}
