/*
 * SmartThermal - simulated_room (ESP-IDF)
 *
 * Runs the controller against a simulated room with accelerated time (one simulated
 * minute per tick of SIM_MS_PER_MINUTE), so it works without sensors. Watch the model
 * learn the house and the preheat reaching the comfort periods on time.
 *
 * In a real project: replace the simulation with the room sensor, SNTP time
 * (time(), localtime_r()) and a GPIO/relay driven by the value returned by update().
 */
#include <math.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "smart_thermal_room.h"

#ifndef SIM_MS_PER_MINUTE
#define SIM_MS_PER_MINUTE 20
#endif

static const float SIM_K = 1.0f / 18.0f, SIM_P = 3.2f, SIM_TAU = 35.0f, SIM_DELAY = 4.0f;

static float outdoor_temp(uint32_t minute_abs) {
    float hour = static_cast<float>(minute_abs % 1440UL) / 60.0f;
    return 5.0f + 4.0f * sinf(2.0f * 3.14159265f * (hour - 12.0f) / 24.0f);
}

static void print_line(const char* line) {
    printf("%s\n", line);
}

extern "C" void app_main(void) {
    static smart_thermal_room room;  // static: keep it off the task stack
    room.begin(NULL);
    static const char* const program[] = {
        "L Comfort 21.0",
        "L Eco 17.0",
        "L Night 18.0",
        "D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Night",
        "D Sat-Sun 08:00=Comfort 23:00=Night",
    };
    for (size_t i = 0; i < sizeof(program) / sizeof(program[0]); i++) {
        uint8_t col = 0;
        if (room.parse_line(program[i], &col) != SMART_THERMAL_OK) {
            printf("program error in '%s' at column %u\n", program[i], col);
        }
    }
    printf("SmartThermal simulated room. Program:\n");
    room.print_program(print_line);

    float sim_t = 18.0f, sim_h = 0.0f, sim_on = 0.0f;
    uint8_t heat = 0;
    for (uint32_t minute_abs = 0;; minute_abs++) {
        float te = outdoor_temp(minute_abs);
        sim_on = heat ? sim_on + 1.0f : 0.0f;
        float u = (heat && sim_on >= SIM_DELAY) ? 1.0f : 0.0f;
        float a = expf(-1.0f / SIM_TAU);
        float h1 = u + (sim_h - u) * a;
        sim_t += (1.0f / 60.0f) * (-SIM_K * (sim_t - te) + SIM_P * 0.5f * (sim_h + h1));
        sim_h = h1;
        float meas = floorf(sim_t / 0.0625f + 0.5f) * 0.0625f;

        SMART_THERMAL_Time t;
        t.mono_s = 1000000UL + minute_abs * 60UL;
        t.dow = static_cast<uint8_t>((minute_abs / 1440UL) % 7UL);
        t.minute_of_day = static_cast<uint16_t>(minute_abs % 1440UL);
        t.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
        heat = room.update(t, meas, te);

        if (minute_abs % 30UL == 0UL) {
            printf("d%lu %02u:%02u T %.2f Te %.1f SP %.1f %s out %u state %u preheat in %d | "
                   "1/k %.1fh P %.2f tau %.1f L %.1f conf %u%%\n",
                   static_cast<unsigned long>(minute_abs / 1440UL), t.minute_of_day / 60U,
                   t.minute_of_day % 60U, meas, te, room.get_setpoint(), room.get_active_level_name(), heat,
                   room.get_state(), room.get_preheat_start_in_min(), room.get_house_time_constant_h(),
                   room.get_heating_power(), room.get_radiator_time_constant_min(), room.get_boiler_delay_min(),
                   room.get_model_confidence());
        }
        vTaskDelay(pdMS_TO_TICKS(SIM_MS_PER_MINUTE) > 0 ? pdMS_TO_TICKS(SIM_MS_PER_MINUTE) : 1);
    }
}
