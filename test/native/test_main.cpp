/**
 * Native (PC) tests of SmartThermal.
 *
 * Build (MSVC):  test\native\build_msvc.bat
 * Build (gcc):   g++ -std=c++11 -O2 -DSMART_THERMAL_NATIVE -I src/core src/core/*.cpp \
 *                    test/native/test_main.cpp -o st_test
 *
 * 1. Schedule and text format unit tests.
 * 2. Closed-loop simulation of a "true" house (parameters unknown to the library):
 *    weeks of operation with cold nights, cooking on workday evenings, random
 *    domestic-hot-water delays, an open window. Checks learning, arrival temperature
 *    at the start of each comfort period and overshoot.
 * 3. Indoor-only operation (no outdoor sensor).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "smart_thermal_room.h"

static int g_fail = 0;
static int g_checks = 0;

#define CHECK(cond, ...)                                  \
    do {                                                  \
        g_checks++;                                       \
        if (!(cond)) {                                    \
            g_fail++;                                     \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
        }                                                 \
    } while (0)

/* ------------------------------------------------------------------------- */
/* 1. Schedule / text                                                         */
/* ------------------------------------------------------------------------- */

static char g_print[2048];
static void collect(const char* line) {
    strcat(g_print, line);
    strcat(g_print, "\n");
}

static void test_schedule() {
    printf("[schedule]\n");
    smart_thermal_room room;
    uint8_t pos = 0;
    CHECK(room.parse_line("L Comfort 21.0", &pos) == SMART_THERMAL_OK, "level");
    CHECK(room.parse_line("L Eco 17", &pos) == SMART_THERMAL_OK, "level int");
    CHECK(room.parse_line("L Night 18,5", &pos) == SMART_THERMAL_OK, "level comma");
    CHECK(room.parse_line("# comment", &pos) == SMART_THERMAL_OK, "comment");
    CHECK(room.parse_line("   ", &pos) == SMART_THERMAL_OK, "empty");
    CHECK(room.parse_line("D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Night", &pos) ==
              SMART_THERMAL_OK, "weekdays pos=%u", pos);
    CHECK(room.parse_line("D Sat,Sun 08:00=comfort 23:00=2", &pos) == SMART_THERMAL_OK, "weekend pos=%u", pos);

    // errors and atomicity
    CHECK(room.parse_line("D Mon 06:30=Comfort 25:00=Eco", &pos) == SMART_THERMAL_ERR_SYNTAX && pos == 20,
          "hour range pos=%u", pos);
    CHECK(room.parse_line("D Mon 06:30=Nope", &pos) == SMART_THERMAL_ERR_LEVEL && pos == 12, "unknown level pos=%u",
          pos);
    CHECK(room.parse_line("D Mon 06:30=Eco 06:30=Comfort", &pos) == SMART_THERMAL_ERR_ORDER, "dup minute");
    CHECK(room.parse_line("L Hot 31", &pos) == SMART_THERMAL_ERR_TEMP_RANGE, "temp range");
    CHECK(room.parse_line("X foo", &pos) == SMART_THERMAL_ERR_SYNTAX && pos == 0, "cmd");
    CHECK(room.parse_line("L 1abc 20", &pos) == SMART_THERMAL_ERR_LEVEL, "digit name");
    SMART_THERMAL_Switch pts[10];
    CHECK(room.get_day(SMART_THERMAL_MON, pts, 10) == 4 && pts[0].minute == 390, "monday untouched");

    // queries
    CHECK(fabsf(room.get_setpoint_at(SMART_THERMAL_MON, 7 * 60) - 21.0f) < 0.01f, "mon 07:00");
    CHECK(fabsf(room.get_setpoint_at(SMART_THERMAL_MON, 5 * 60) - 18.5f) < 0.01f, "mon 05:00 from sunday night");
    CHECK(fabsf(room.get_setpoint_at(SMART_THERMAL_SAT, 7 * 60) - 18.5f) < 0.01f, "sat 07:00 from friday");
    CHECK(fabsf(room.get_setpoint_at(SMART_THERMAL_SUN, 12 * 60) - 21.0f) < 0.01f, "sun noon");

    // print -> parse round trip
    g_print[0] = '\0';
    room.print_program(collect);
    printf("%s", g_print);
    CHECK(strstr(g_print, "D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Night") != NULL, "print days");
    CHECK(strstr(g_print, "L Night 18.5") != NULL, "print level");

    smart_thermal_room room2;
    char copy[2048];
    strcpy(copy, g_print);
    for (char* line = strtok(copy, "\n"); line != NULL; line = strtok(NULL, "\n")) {
        CHECK(room2.parse_line(line, &pos) == SMART_THERMAL_OK, "reparse '%s'", line);
    }
    SMART_THERMAL_Program a, b;
    room.get_program(&a);
    room2.get_program(&b);
    CHECK(a.crc == b.crc, "round trip crc %04x %04x", a.crc, b.crc);

    // binary program
    smart_thermal_room room3;
    CHECK(room3.set_program(&a) == SMART_THERMAL_OK, "set_program");
    a.days[0].pts[0].minute = 391;
    CHECK(room3.set_program(&a) == SMART_THERMAL_ERR_CRC, "crc detects change");
    smart_thermal_program_seal(&a);
    CHECK(room3.set_program(&a) == SMART_THERMAL_OK, "sealed");
    a.days[0].pts[1].minute = 391;  // duplicate with pts[0]
    smart_thermal_program_seal(&a);
    CHECK(room3.set_program(&a) == SMART_THERMAL_ERR_ORDER, "duplicate rejected");

    // empty program: OFF (antifreeze)
    smart_thermal_room empty;
    CHECK(fabsf(empty.get_setpoint_at(SMART_THERMAL_WED, 600) - 5.0f) < 0.01f, "empty = antifreeze");

    // time helper: Sunday 0 -> 6
    SMART_THERMAL_Time t = smart_thermal_make_time(100, 0, 23, 59);
    CHECK(t.dow == 6 && t.minute_of_day == 1439 && (t.flags & SMART_THERMAL_TIME_LOCAL_OK), "make_time");
}

/* ------------------------------------------------------------------------- */
/* 2. House simulation                                                        */
/* ------------------------------------------------------------------------- */

struct house {
    float k, p, tau, t, h;
    float delay_min;        // boiler delay of the current ON period
    float on_elapsed_min;
    int   cmd;
    float window_k;         // extra loss while a window is open
};

static uint32_t g_rng = 12345;
static float frand() {
    g_rng = g_rng * 1103515245u + 12345u;
    return static_cast<float>((g_rng >> 8) & 0xFFFF) / 65535.0f;
}

static float outdoor(float day_f, float base) {
    // daily swing, minimum at 6:00, slowly colder over the weeks
    float hour = fmodf(day_f, 1.0f) * 24.0f;
    return base - 0.15f * day_f + 4.0f * sinf(2.0f * 3.14159265f * (hour - 12.0f) / 24.0f);
}

static float internal_gain(int dow, int minute, int day) {
    bool workday = dow < 5;
    if (workday && minute >= 19 * 60 && minute < 20 * 60 + 30) return 1.2f;  // cooking
    if (!workday && (day % 2) == 0 && minute >= 12 * 60 && minute < 14 * 60) return 1.0f;
    return 0.0f;
}

static void house_step(house* hs, int cmd, float te, float q, float dt_min) {
    if (cmd && !hs->cmd) {
        hs->on_elapsed_min = 0.0f;
        hs->delay_min = 3.0f + ((frand() < 0.2f) ? 6.0f : 0.0f);  // DHW priority sometimes
    }
    hs->cmd = cmd;
    if (cmd) hs->on_elapsed_min += dt_min;
    float u = (cmd && hs->on_elapsed_min >= hs->delay_min) ? 1.0f : 0.0f;
    float a = expf(-dt_min / hs->tau);
    float h1 = u + (hs->h - u) * a;
    float hav = 0.5f * (hs->h + h1);
    float phi = powf((60.0f - hs->t) / 40.0f, 1.3f);
    hs->t += dt_min / 60.0f * (-(hs->k + hs->window_k) * (hs->t - te) + hs->p * hav * phi + q);
    hs->h = h1;
}

struct metrics {
    float arr_err_sum;
    int   arr_n;
    float arr_err_max;
    float over_max;
    int   cycles;
};

static const char* PROGRAM[] = {
    "L Comfort 21.0",
    "L Eco 17.0",
    "L Night 18.0",
    "D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Night",
    "D Sat-Sun 08:00=Comfort 23:00=Night",
};

static void run_house(const char* title, int days, bool use_ext, float ext_base, bool window_event,
                      int report_from_day, metrics* m, smart_thermal_room* room_out, int vac_from = -1,
                      int vac_to = -1) {
    printf("[%s]\n", title);
    smart_thermal_room room;
    SMART_THERMAL_Config cfg;
    smart_thermal_default_config(&cfg);
    cfg.t_flow_c = 60.0f;
    room.begin(&cfg);
    for (unsigned i = 0; i < sizeof(PROGRAM) / sizeof(PROGRAM[0]); i++) room.parse_line(PROGRAM[i], NULL);

    house hs;
    hs.k = 1.0f / 18.0f;
    hs.p = 3.2f;
    hs.tau = 35.0f;
    hs.t = 18.0f;
    hs.h = 0.0f;
    hs.delay_min = 3.0f;
    hs.on_elapsed_min = 0.0f;
    hs.cmd = 0;
    hs.window_k = 0.0f;

    memset(m, 0, sizeof(*m));
    uint32_t mono0 = 1700000000u;
    int out = 0;
    int last_out = 0;
    float over_this_period = 0.0f;
    float sp_prev = -1.0f;
    bool reached = false;      // room has come down to the current setpoint
    int since_gain_min = 10000;

    for (int minute_abs = 0; minute_abs < days * 1440; minute_abs++) {
        int day = minute_abs / 1440;
        int dow = day % 7;  // day 0 = Monday
        int mod = minute_abs % 1440;
        float day_f = static_cast<float>(minute_abs) / 1440.0f;
        float te = outdoor(day_f, ext_base);
        float q = internal_gain(dow, mod, day);
        bool away = (vac_from >= 0 && (day > vac_from || (day == vac_from && mod >= 8 * 60)) &&
                     (day < vac_to || (day == vac_to && mod < 17 * 60 + 30)));
        if (away) q = 0.0f;  // nobody at home
        if (vac_from >= 0 && day == vac_from && mod == 8 * 60) {
            // vacation until day vac_to 17:30, keeping 16 °C
            room.set_vacation(mono0 + static_cast<uint32_t>(vac_to * 1440 + 17 * 60 + 30) * 60u, 16.0f);
        }

        hs.window_k = 0.0f;
        if (window_event && day == 9 && mod >= 7 * 60 + 40 && mod < 7 * 60 + 55) hs.window_k = 2.5f;

        // plant: 6 sub-steps of 10 s
        for (int s = 0; s < 6; s++) house_step(&hs, out, te, q, 1.0f / 6.0f);

        // sensor: DS18B20 quantisation
        float meas = floorf(hs.t / 0.0625f + 0.5f) * 0.0625f;
        SMART_THERMAL_Time tm;
        tm.mono_s = mono0 + static_cast<uint32_t>(minute_abs) * 60u;
        tm.dow = static_cast<uint8_t>(dow);
        tm.minute_of_day = static_cast<uint16_t>(mod);
        tm.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
        SMART_THERMAL_Inputs in = smart_thermal_make_inputs(tm, meas, use_ext ? te : NAN);
        out = room.update(in);
        if (out && !last_out) m->cycles++;
        last_out = out;

        if (day >= report_from_day) {
            // arrival at the start of each comfort period (setpoint jumps up)
            bool start = (dow < 5 && (mod == 6 * 60 + 30 || mod == 17 * 60 + 30)) || (dow >= 5 && mod == 8 * 60);
            if (start && room.get_setpoint() < 20.9f) start = false;  // vacation: no comfort period
            if (start) {
                float err = hs.t - (21.0f - 0.5f);
                if (vac_to >= 0 && day == vac_to && mod == 17 * 60 + 30) {
                    printf("  return from vacation: arrival %.2f (err %+.2f)\n", hs.t, err);
                }
                m->arr_err_sum += fabsf(err);
                m->arr_n++;
                if (fabsf(err) > m->arr_err_max) m->arr_err_max = fabsf(err);
                if (fabsf(err) > 0.6f) {
                    printf("  day %d %02d:%02d arrival %.2f (err %+.2f) Te %.1f\n", day, mod / 60, mod % 60, hs.t,
                           err, te);
                }
            }
            // overshoot over the setpoint, measured once the room has been at or below it
            // (coasting down after a lower period starts is not an overshoot); cooking/sun
            // gains and the 3 hours after them are excluded: the controller cannot remove heat
            float sp = room.get_setpoint();
            SMART_THERMAL_Change nc;
            if (room.get_next_change(&nc) && nc.in_min <= 240 && nc.temp_c > sp) sp = nc.temp_c;  // preheat
            if (sp != sp_prev) {
                sp_prev = sp;
                reached = false;
            }
            if (hs.t <= sp + 0.1f) reached = true;
            since_gain_min = (q > 0.0f) ? 0 : since_gain_min + 1;
            if (reached && since_gain_min > 180 && hs.window_k == 0.0f && hs.t - sp > over_this_period) {
                over_this_period = hs.t - sp;
                if (over_this_period > 0.5f && over_this_period < 0.52f) {
                    printf("  overshoot day %d %02d:%02d T %.2f sp %.1f\n", day, mod / 60, mod % 60, hs.t, sp);
                }
            }
            if (mod == 0) {
                if (over_this_period > m->over_max) m->over_max = over_this_period;
                over_this_period = 0.0f;
            }
        }
        if (mod == 23 * 60) {
            printf("  day %2d %s Te %5.1f | 1/k %5.1fh (true %4.1f) P %4.2f (true %4.2f) tau %5.1f (true %4.1f) "
                   "L %4.1f | conf %3u%% mode %u Tev %5.1f\n",
                   day, (dow < 5) ? "wd" : "we", te, room.get_house_time_constant_h(), 1.0f / hs.k,
                   room.get_heating_power(), hs.p, room.get_radiator_time_constant_min(), hs.tau,
                   room.get_boiler_delay_min(), room.get_model_confidence(), room.get_mode(),
                   room.get_virtual_t_ext());
        }
        if (window_event && day == 9 && mod == 7 * 60 + 50) {
            CHECK(room.is_window_open(), "window detected");
            CHECK(room.get_output() == 0, "heating off with window open");
        }
    }
    if (m->arr_n > 0) {
        printf("  arrival |err| mean %.2f max %.2f over %d starts, max overshoot %.2f, cycles %d\n",
               m->arr_err_sum / m->arr_n, m->arr_err_max, m->arr_n, m->over_max, m->cycles);
    }
    if (room_out != NULL) *room_out = room;
}

static void test_exports(smart_thermal_room& room) {
    printf("[exports]\n");
    // binary model: portable bytes, exact round trip
    uint8_t a[SMART_THERMAL_MODEL_BIN_SIZE], b[SMART_THERMAL_MODEL_BIN_SIZE];
    size_t la = room.export_model_bin(a, sizeof(a));
    CHECK(la == SMART_THERMAL_MODEL_BIN_SIZE, "model bin size %u", static_cast<unsigned>(la));
    CHECK(room.export_model_bin(a, sizeof(a) - 1) == 0, "too small buffer");
    smart_thermal_room other;
    CHECK(other.import_model_bin(a, la) == SMART_THERMAL_OK, "model bin import");
    size_t lb = other.export_model_bin(b, sizeof(b));
    CHECK(lb == la && memcmp(a, b, la) == 0, "model bin round trip");
    a[10] ^= 0x01;
    CHECK(other.import_model_bin(a, la) == SMART_THERMAL_ERR_CRC, "model bin crc");
    a[10] ^= 0x01;
    a[2] = 99;
    CHECK(other.import_model_bin(a, la) == SMART_THERMAL_ERR_VERSION, "model bin format");

    // binary program
    uint8_t pb[SMART_THERMAL_PROGRAM_BIN_MAX];
    size_t lp = room.export_program_bin(pb, sizeof(pb));
    smart_thermal_room other2;
    CHECK(lp > 6 && other2.import_program_bin(pb, lp) == SMART_THERMAL_OK, "program bin %u", static_cast<unsigned>(lp));
    CHECK(fabsf(other2.get_setpoint_at(SMART_THERMAL_TUE, 7 * 60) - 21.0f) < 0.01f, "program bin content");

    // text model: print, parse in another room, same values (text rounding)
    g_print[0] = '\0';
    room.print_model(collect);
    printf("%s", g_print);
    smart_thermal_room other3;
    char copy[2048];
    strcpy(copy, g_print);
    uint8_t pos = 0;
    for (char* line = strtok(copy, "\n"); line != NULL; line = strtok(NULL, "\n")) {
        CHECK(other3.parse_line(line, &pos) == SMART_THERMAL_OK, "model line '%s' pos %u", line, pos);
    }
    CHECK(fabsf(other3.get_heating_power() - room.get_heating_power()) < 0.001f, "text P");
    CHECK(fabsf(other3.get_house_time_constant_h() - room.get_house_time_constant_h()) < 0.01f, "text Th");
    CHECK(other3.get_model_confidence() == room.get_model_confidence(), "text confidence %u %u",
          other3.get_model_confidence(), room.get_model_confidence());

    // tolerant import: unknown keys ignored, out of range clamped, missing kept
    CHECK(other3.parse_line("M P=99 future=1 tau=40", &pos) == SMART_THERMAL_OK, "tolerant M");
    CHECK(fabsf(other3.get_heating_power() - 10.0f) < 0.001f, "P clamped");
    CHECK(fabsf(other3.get_radiator_time_constant_min() - 40.0f) < 0.001f, "tau set");
    CHECK(fabsf(other3.get_house_time_constant_h() - room.get_house_time_constant_h()) < 0.01f, "Th kept");
    CHECK(other3.parse_line("M P=abc", &pos) == SMART_THERMAL_ERR_SYNTAX && pos == 4, "syntax pos %u", pos);
    CHECK(fabsf(other3.get_heating_power() - 10.0f) < 0.001f, "atomic on error");
    CHECK(other3.parse_line("Q 1 2", &pos) == SMART_THERMAL_OK, "short Q");
}

/* house plant matching the library defaults, for pulse tests */
static void pulse_run(smart_thermal_room& room, bool sensors, bool boiler_fires, int* on_minutes) {
    house hs;
    hs.k = 1.0f / 25.0f;
    hs.p = 2.0f;
    hs.tau = 25.0f;
    hs.t = 20.0f;
    hs.h = 0.0f;
    hs.delay_min = 5.0f;
    hs.on_elapsed_min = 0.0f;
    hs.cmd = 0;
    hs.window_k = 0.0f;
    int out = 0;
    *on_minutes = 0;
    SMART_THERMAL_Time tm;
    tm.dow = SMART_THERMAL_WED;
    tm.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
    for (int m = 0; m < 240; m++) {
        tm.mono_s = 5000u + static_cast<uint32_t>(m) * 60u;
        tm.minute_of_day = static_cast<uint16_t>(600 + m);
        for (int s = 0; s < 6; s++) house_step(&hs, out, 5.0f, 0.0f, 1.0f / 6.0f);
        SMART_THERMAL_Inputs in = smart_thermal_make_inputs(tm, floorf(hs.t / 0.0625f + 0.5f) * 0.0625f, 5.0f);
        if (sensors) {
            // flow hot 3 min after ON, return following it in ~8 min
            float on = hs.cmd ? hs.on_elapsed_min : 0.0f;
            float flow = (boiler_fires && on >= 3.0f) ? 60.0f : 20.0f;
            float frac = (on > 3.0f) ? (on - 3.0f) / 8.0f : 0.0f;
            if (frac > 1.0f) frac = 1.0f;
            in.t_flow = flow;
            in.t_return = boiler_fires ? 20.0f + (flow - 20.0f) * frac : 20.0f;
        }
        if (m == 60) room.heat_radiators();
        out = room.update(in);
        if (m >= 60 && out) (*on_minutes)++;
        if (m >= 60 && !out) break;
    }
}

static void test_pulse() {
    printf("[radiator pulse]\n");
    SMART_THERMAL_Config cfg;
    smart_thermal_default_config(&cfg);
    int on = 0;

    smart_thermal_room r1;  // no program: antifreeze only, the room never asks for heat
    r1.begin(&cfg);
    pulse_run(r1, false, true, &on);
    printf("  model only: %d min (h_cut %.2f)\n", on, r1.get_radiator_warm_charge());
    CHECK(on >= 11 && on <= 19, "pulse without sensors ~15 min: %d", on);

    smart_thermal_room r2;
    r2.begin(&cfg);
    float h0 = r2.get_radiator_warm_charge();
    pulse_run(r2, true, true, &on);
    printf("  flow/return: %d min, h_cut %.2f -> %.2f\n", on, h0, r2.get_radiator_warm_charge());
    CHECK(on >= 7 && on <= 11, "pulse with sensors ~9 min: %d", on);
    CHECK(r2.get_radiator_warm_charge() < h0, "h_cut calibrated by the sensors");

    smart_thermal_room r3;
    r3.begin(&cfg);
    pulse_run(r3, true, false, &on);
    CHECK(on == 30, "safety timeout 30 min: %d", on);
}

static void test_house() {
    metrics m;
    smart_thermal_room room;
    run_house("house, outdoor sensor", 28, true, 6.0f, true, 14, &m, &room);
    CHECK(room.get_model_confidence() >= 60, "confidence %u", room.get_model_confidence());
    CHECK(room.get_mode() == SMART_THERMAL_MODE_FULL, "mode FULL");
    float tk = room.get_house_time_constant_h();
    CHECK(tk > 12.0f && tk < 26.0f, "1/k learned %.1f (true 18)", tk);
    CHECK(room.get_heating_power() > 2.2f && room.get_heating_power() < 4.5f, "P learned %.2f (true 3.2)",
          room.get_heating_power());
    CHECK(room.get_radiator_time_constant_min() > 20.0f && room.get_radiator_time_constant_min() < 55.0f,
          "tau learned %.1f (true 35)", room.get_radiator_time_constant_min());
    CHECK(m.arr_n > 0 && m.arr_err_sum / m.arr_n < 0.35f, "mean arrival error %.2f", m.arr_err_sum / m.arr_n);
    CHECK(m.arr_err_max < 0.9f, "max arrival error %.2f", m.arr_err_max);
    CHECK(m.over_max < 0.6f, "max overshoot %.2f", m.over_max);

    test_exports(room);

    metrics mc;
    smart_thermal_room roomc;
    run_house("house, cold winter (Te -6..+2)", 21, true, 0.0f, false, 10, &mc, &roomc);
    CHECK(mc.arr_n > 0 && mc.arr_err_sum / mc.arr_n < 0.4f, "cold mean arrival error %.2f",
          mc.arr_err_sum / mc.arr_n);
    CHECK(mc.over_max < 0.6f, "cold max overshoot %.2f", mc.over_max);

    metrics mv;
    smart_thermal_room roomv;
    run_house("house, one week of vacation at 16 C", 28, true, 6.0f, false, 7, &mv, &roomv, 7, 14);
    CHECK(mv.arr_n > 0 && mv.arr_err_sum / mv.arr_n < 0.35f, "vacation mean arrival error %.2f",
          mv.arr_err_sum / mv.arr_n);
    CHECK(mv.arr_err_max < 0.9f, "vacation max arrival error %.2f", mv.arr_err_max);
    g_print[0] = '\0';
    roomv.print_model(collect);
    printf("%s", g_print);

    metrics m2;
    smart_thermal_room room2;
    run_house("house, indoor only", 28, false, 6.0f, false, 14, &m2, &room2);
    CHECK(room2.get_mode() == SMART_THERMAL_MODE_INDOOR_ONLY, "mode INDOOR_ONLY (%u)", room2.get_mode());
    CHECK(m2.arr_n > 0 && m2.arr_err_sum / m2.arr_n < 0.5f, "indoor mean arrival error %.2f",
          m2.arr_err_sum / m2.arr_n);
    CHECK(m2.over_max < 0.8f, "indoor max overshoot %.2f", m2.over_max);
}

/* ------------------------------------------------------------------------- */
/* 3. Overrides, force, fault                                                 */
/* ------------------------------------------------------------------------- */

static void test_overrides() {
    printf("[overrides]\n");
    smart_thermal_room room;
    for (unsigned i = 0; i < sizeof(PROGRAM) / sizeof(PROGRAM[0]); i++) room.parse_line(PROGRAM[i], NULL);
    uint32_t mono = 1000;
    SMART_THERMAL_Time tm;
    tm.dow = SMART_THERMAL_TUE;
    tm.minute_of_day = 10 * 60;  // 10:00 Eco
    tm.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
    tm.mono_s = mono;
    room.update(tm, 19.0f, 5.0f);
    CHECK(fabsf(room.get_setpoint() - 17.0f) < 0.01f, "eco %.1f", room.get_setpoint());

    room.set_override_until_next(22.0f);
    tm.mono_s += 60;
    tm.minute_of_day++;
    room.update(tm, 19.0f, 5.0f);
    CHECK(fabsf(room.get_setpoint() - 22.0f) < 0.01f, "override %.1f", room.get_setpoint());
    SMART_THERMAL_OverrideInfo oi;
    room.get_override_info(&oi);
    CHECK(oi.type == SMART_THERMAL_OVERRIDE_UNTIL_NEXT && oi.remaining_min == 449, "until next rem %u",
          oi.remaining_min);

    room.set_away_until(18, 30, NAN);
    tm.mono_s += 60;
    tm.minute_of_day++;
    room.update(tm, 19.0f, 5.0f);
    CHECK(fabsf(room.get_setpoint() - 5.0f) < 0.01f, "away antifreeze %.1f", room.get_setpoint());
    CHECK(strcmp(room.get_active_level_name(), "AWAY") == 0, "away name");
    SMART_THERMAL_Change ch;
    CHECK(room.get_next_change(&ch) && ch.in_min == 18 * 60 + 30 - (10 * 60 + 2), "next change %u", ch.in_min);
    CHECK(fabsf(ch.temp_c - 21.0f) < 0.01f, "after away: comfort %.1f", ch.temp_c);

    room.force_on_for(20);
    tm.mono_s += 60;
    tm.minute_of_day++;
    uint8_t o = room.update(tm, 25.0f, 5.0f);
    CHECK(o == 1 && room.get_state() == SMART_THERMAL_STATE_FORCED, "forced on at 25 °C");
    CHECK(room.get_force_remaining_min() == 19, "force rem %u", room.get_force_remaining_min());

    // sensor fault: hold for 3 minutes, then fault_mode OFF (force still wins)
    room.clear_force();
    for (int i = 0; i < 4; i++) {
        tm.mono_s += 60;
        tm.minute_of_day++;
        o = room.update(tm, NAN, 5.0f);
    }
    CHECK(room.get_mode() == SMART_THERMAL_MODE_FAULT && o == 0, "fault off");

    // time discontinuity does not break anything
    tm.mono_s += 7200;
    room.update(tm, 19.0f, 5.0f);
    CHECK(room.get_mode() != SMART_THERMAL_MODE_FAULT, "recovered");
}

int main() {
    test_schedule();
    test_overrides();
    test_pulse();
    test_house();
    printf("\n%d checks, %d failed\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
