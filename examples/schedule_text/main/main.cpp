/*
 * SmartThermal - schedule_text (ESP-IDF)
 *
 * Loads a weekly program from text lines (as a remote front-end would forward them),
 * shows how errors are reported, prints the program back, stores it as a binary blob
 * with CRC and restores it into a second room.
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

    // binary copy (e.g. for NVS) and restore
    static SMART_THERMAL_Program blob;
    room.get_program(&blob);
    printf("binary program: %u bytes, crc 0x%04X\n", static_cast<unsigned>(sizeof(blob)), blob.crc);
    static smart_thermal_room other;
    other.begin(NULL);
    printf("restore: %d\n", static_cast<int>(other.set_program(&blob)));
    printf("Monday 07:00 setpoint on the copy: %.1f\n", other.get_setpoint_at(SMART_THERMAL_MON, 7 * 60));

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
