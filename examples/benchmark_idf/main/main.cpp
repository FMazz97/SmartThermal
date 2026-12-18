/*
 * SmartThermal - benchmark_idf (ESP-IDF)
 *
 * Runs the library against a simulated house at full speed (no sensors needed) and
 * reports, once per simulated hour, the CPU time of update() and the lowest free stack
 * of this task, together with the room and the learned model. 28 + 2 simulated days.
 *
 * Output on the console (115200): CSV rows, plus comment lines starting with '#'
 * ("#cols:" names the columns). Record it with scripts/serial_csv_logger.py.
 * The same scenario runs on the PC (test/native/bench_main.cpp) to compare the results.
 */
#include <stdio.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "smart_thermal_room.h"
#include "bench_sim.h"

static smart_thermal_room room;
static bench_ctx bench;

static uint32_t now_us(void) {
    return static_cast<uint32_t>(esp_timer_get_time());
}

static int32_t free_mem(void) {
    return static_cast<int32_t>(uxTaskGetStackHighWaterMark(NULL));  // bytes on ESP-IDF
}

static void write_line(const char* line) {
    printf("%s\n", line);
}

extern "C" void app_main(void) {
    vTaskDelay(pdMS_TO_TICKS(3000));  // let the PC logger open the port after the reset
    bench_begin(&bench, &room, write_line);
    uint32_t n = 0;
    while (bench_step(&bench, now_us, free_mem)) {
        if (++n % 60U == 0U) vTaskDelay(1);  // let IDLE run (task watchdog)
    }
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
