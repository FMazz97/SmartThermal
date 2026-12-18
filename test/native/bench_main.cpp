/**
 * PC reference of the Benchmark example: same scenario (examples/Benchmark/bench_sim.h),
 * same CSV on stdout. Compare it with the output of a board to spot platform
 * differences (AVR float library, formatting) and to read the CPU time of update().
 */
#include <chrono>
#include <stdio.h>

#include "smart_thermal_room.h"
#include "../../examples/Benchmark/bench_sim.h"

static smart_thermal_room room;
static bench_ctx bench;

static uint32_t now_us(void) {
    using namespace std::chrono;
    return static_cast<uint32_t>(
        duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

static int32_t free_mem(void) {
    return -1;
}

static void write_line(const char* line) {
    printf("%s\n", line);
}

int main() {
    bench_begin(&bench, &room, write_line);
    while (bench_step(&bench, now_us, free_mem)) {
    }
    return 0;
}
