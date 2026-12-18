/*
 * SmartThermal - schedule_text (ESP-IDF)
 *
 * Loads a weekly program from text lines (as a remote front-end would forward them),
 * shows how errors are reported, prints the program and the learned model back, and
 * copies both into a second room with the portable binary format (the same bytes on
 * AVR and ESP32: an export from an Arduino Mega can be imported here and vice versa).
 */
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "smart_thermal_room.h"

static void print_line(const char* line) {
    printf("  %s\n", line);
}

static void apply(smart_thermal_room& room, const char* line) {
    uint8_t col = 0;
    SMART_THERMAL_Err e = room.parse_line(line, &col);
    if (e == SMART_THERMAL_OK) {
        printf("ok    %s\n", line);
    } else {
        printf("error %s\n      %*s^ (code %d)\n", line, col, "", static_cast<int>(e));
    }
}

extern "C" void app_main(void) {
    static smart_thermal_room room;
    room.begin(NULL);

    apply(room, "L Comfort 21.0");
    apply(room, "L Eco 17.0");
    apply(room, "L Night 18.0");
    apply(room, "D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Night");
    apply(room, "D Sat,Sun 08:00=Comfort 23:00=Night");
    apply(room, "D Wed 06:30=Comfort 25:00=Eco");      // error: hour
    apply(room, "D Thu 06:30=Lunch");                  // error: unknown level

    printf("program:\n");
    room.print_program(print_line);

    printf("learned model (text export):\n");
    room.print_model(print_line);

    // portable binary copy (e.g. for NVS or to send to another board) and restore
    static uint8_t prog[SMART_THERMAL_PROGRAM_BIN_MAX];
    static uint8_t model[SMART_THERMAL_MODEL_BIN_SIZE];
    size_t lp = room.export_program_bin(prog, sizeof(prog));
    size_t lm = room.export_model_bin(model, sizeof(model));
    printf("binary program: %u bytes, binary model: %u bytes\n", static_cast<unsigned>(lp),
           static_cast<unsigned>(lm));
    static smart_thermal_room other;
    other.begin(NULL);
    printf("restore program: %d, model: %d\n", static_cast<int>(other.import_program_bin(prog, lp)),
           static_cast<int>(other.import_model_bin(model, lm)));
    printf("Monday 07:00 setpoint on the copy: %.1f\n", other.get_setpoint_at(SMART_THERMAL_MON, 7 * 60));

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
