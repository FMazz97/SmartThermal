/**
 * Native (PC) tests of SmartThermal.
 *
 * Build (MSVC):  test\native\build_msvc.bat
 * Build (gcc):   see .github/workflows/native-tests.yml (core objects, then this file;
 *                no wildcard written here: a slash-star inside this comment breaks -Werror)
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
#include "smart_thermal_util.h"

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

static const float SIM_FLOW_C = 60.0f;   // usual boiler flow while heating the radiators (return 50)

struct house {
    float k, p, tau, t, h;
    float delay_min;        // boiler delay of the current ON period
    float on_elapsed_min;
    int   cmd;
    float window_k;         // extra loss while a window is open
    /* optional second node (walls, furniture): two time constants */
    bool  two_node;
    float m;                // mass temperature
    float k_am;             // air -> mass exchange, seen by the air (1/h)
    float k_ma;             // the same exchange seen by the mass (1/h)
    float k_me;             // mass -> outdoor (1/h)
    /* optional domestic hot water priority in the middle of an ON period */
    bool  dhw_mid;
    float dhw_left_min;     // minutes of the current interruption
    /* optional flow/return probes at the manifold */
    float probe;            // stagnant water temperature at the probes (pump stopped)
    float flow, ret;        // last probe readings
    float flow_c;           // boiler setting now
    bool  blocked;          // the boiler serves hot water: no heat to the radiators (heat_blocked)
};

static void house_init(house* hs, float k, float p, float tau, float t0) {
    memset(hs, 0, sizeof(*hs));
    hs->k = k;
    hs->p = p;
    hs->tau = tau;
    hs->t = t0;
    hs->m = t0;
    hs->delay_min = 3.0f;
    hs->probe = t0;
    hs->flow_c = SIM_FLOW_C;
    hs->flow = t0;
    hs->ret = t0;
}

static uint32_t g_noise_rng = 7;
/* about gaussian, sigma 1; its own sequence, so the noise does not change the house */
static float gauss() {
    float a = -6.0f;
    for (int i = 0; i < 12; i++) {
        g_noise_rng = g_noise_rng * 1103515245u + 12345u;
        a += static_cast<float>((g_noise_rng >> 16) & 0x7FFF) / 32767.0f;
    }
    return a;
}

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
    bool firing = cmd && hs->on_elapsed_min >= hs->delay_min;
    if (hs->dhw_mid && firing) {
        // the boiler serves hot water for a while: no heat into the circuit
        if (hs->dhw_left_min <= 0.0f && frand() < 0.004f * dt_min) hs->dhw_left_min = 8.0f;
        if (hs->dhw_left_min > 0.0f) {
            hs->dhw_left_min -= dt_min;
            firing = false;
        }
    }
    // DHW priority at the start (delay beyond the 3 min ignition) or in the middle
    hs->blocked = cmd && ((hs->delay_min > 3.0f && hs->on_elapsed_min < hs->delay_min) || hs->dhw_left_min > 0.0f);
    float u = firing ? 1.0f : 0.0f;
    float a = expf(-dt_min / hs->tau);
    float h1 = u + (hs->h - u) * a;
    float hav = 0.5f * (hs->h + h1);
    float phi = powf((hs->flow_c - hs->t) / 40.0f, 1.3f);
    float heat = hs->p * hav * phi;
    if (hs->two_node) {
        float dt = -hs->k_am * (hs->t - hs->m) - (hs->k + hs->window_k) * (hs->t - te) + heat + q;
        float dm = hs->k_ma * (hs->t - hs->m) - hs->k_me * (hs->m - te);
        hs->t += dt_min / 60.0f * dt;
        hs->m += dt_min / 60.0f * dm;
    } else {
        hs->t += dt_min / 60.0f * (-(hs->k + hs->window_k) * (hs->t - te) + heat + q);
    }
    hs->h = h1;

    // probes at the manifold: mean radiator water from the charge (EN 442 inverted)
    float hw = (hs->h > 0.0f) ? powf(hs->h, 1.0f / 1.3f) : 0.0f;
    float tw = hs->t + (hs->flow_c - 5.0f - hs->t) * hw;
    if (cmd) {
        // pump running: hot flow while firing, return from the radiators
        hs->flow = firing ? hs->flow_c : tw + 0.5f;
        float r = firing ? 2.0f * tw - hs->flow_c : tw - 0.5f;
        hs->ret = (r > hs->t) ? r : hs->t;
        hs->probe = 0.5f * (hs->flow + hs->ret);
    } else {
        // pump stopped: still water at the probes, cooling toward the boiler room (25 C)
        hs->probe = 25.0f + (hs->probe - 25.0f) * expf(-dt_min / 40.0f);
        hs->flow = hs->probe + 0.3f;
        hs->ret = hs->probe - 0.3f;
    }
}

struct metrics {
    float arr_err_sum;
    float arr_err_signed;
    int   arr_n;
    float arr_err_max;
    float over_max;
    int   cycles;
    float ret_err;            // day out with a return temperature: T - (return - 0.5) at the return
    int   short_on;           // ON periods of at most 3 minutes, from report_from_day
    int   report_days;
    int   unreached;          // setpoint periods >= 30 min never reached (S - 0.1) with the heating off at the end
    int   cold_off_max;       // longest run of minutes below S - 0.3 with the heating off
    int   win_delay;          // minutes from the opening (sim_opts win_*) to the detection, -1 = missed
    int   win_open_min;       // minutes of that window still open after the detection ...
    int   win_open_on;        // ... with the heating on (window taken for closed too early)
    int   win_tail;           // minutes reported open in the 40 after the closing
    int   ups;                // upward setpoint changes
    int   pauses;             // ... with the heating off within 30 min before and on again within 30 min after
    int   on_min;             // minutes with the heating on
    int   false_win_min;      // window reported open while it was closed
    int   win_after_restart;  // ... of which in the 2 hours after a reboot
    int   anom_min;           // minutes with anomaly or learning hold
};

static const char* PROGRAM[] = {
    "L Comfort 21.0",
    "L Eco 17.0",
    "L Night 18.0",
    "D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Night",
    "D Sat-Sun 08:00=Comfort 23:00=Night",
};

/* optional scenario settings; NULL = the reference house of v0.1 */
struct sim_opts {
    float k, p, tau;          // true house (single node: k = losses to outdoor)
    bool  two_node;           // air + mass, see house
    float k_am, k_ma, k_me;
    bool  probes;             // flow/return probes given to the library
    bool  dhw_mid;            // DHW priority in the middle of ON periods
    int   restart_day;        // reboot of the controller (model and program restored), -1 = none
    int   restart_min;        // minute of day of the reboot
    bool  window_off;         // window detection disabled (diagnosis)
    float init_house_tau_h;   // > 0: initial 1/k given to the library (diagnosis)
    const char* model_lines[3];  // model text lines applied after begin() (diagnosis)
    const char* const* program;  // other program (same switch times as PROGRAM), NULL = PROGRAM
    unsigned program_n;
    float comfort_c;             // comfort temperature of that program (arrival target - 0.5)
    uint32_t seed;               // random sequence of the run, 0 = 12345
    int   input_mode;            // room input from a probe read every 30 s: 0 latest reading,
                                 // 1 mean of the 2 readings of the minute, 2 mean of 10 (5 min),
                                 // 3 latest reading with isolated NAN minutes
    bool  block_signal;          // heat_blocked given to the library (DHW priority)
    bool  no_learning;           // learning disabled (wrong model kept, diagnosis of the safety net)
    float flow_cfg_c;            // t_flow_c given to the library, 0 = 60
    float flow_c, flow2_c;       // boiler flow, and the one from day flow2_day (0 = 60, no change)
    int   flow2_day;
    bool  daily_ovr;             // every day at 08:35 comfort_c for 100 min, then back to a lower period
    float noise_c;               // noise of the room probe before the quantisation (sigma)
    int   win_day, win_min;      // win_k > 0: a window open for 15 min from this day and minute
    float win_k;                 // its extra loss (1/h)
    int   win_len;               // its length in minutes, 0 = 15
    bool  win_gust;              // wind in gusts: the loss changes every few minutes, with lulls
    uint8_t preheat_end;         // SMART_THERMAL_PreheatEnd
    int   ovr_day;               // > 0: override at comfort_c + 0.3 for 60 min at 08:30 of that day
    int   away_day;              // > 0: day out from 08:00 at 16 C until away_ret_min ...
    int   away_ret_min;
    float away_ret_temp;         // ... with this return temperature (NAN = program)
};

static void run_house(const char* title, int days, bool use_ext, float ext_base, bool window_event,
                      int report_from_day, metrics* m, smart_thermal_room* room_out, int vac_from = -1,
                      int vac_to = -1, const sim_opts* o = NULL) {
    bool quiet = (title == NULL);
    if (!quiet) printf("[%s]\n", title);
    smart_thermal_room room;
    SMART_THERMAL_Config cfg;
    smart_thermal_default_config(&cfg);
    cfg.t_flow_c = 60.0f;
    if (o != NULL && o->window_off) cfg.window_enable = 0;
    if (o != NULL && o->no_learning) cfg.learning_enable = 0;
    if (o != NULL && o->flow_cfg_c > 0.0f) cfg.t_flow_c = o->flow_cfg_c;
    if (o != NULL) cfg.preheat_end_mode = o->preheat_end;
    if (o != NULL && o->init_house_tau_h > 0.0f) cfg.init_house_tau_h = o->init_house_tau_h;
    room.begin(&cfg);
    if (o != NULL && o->program != NULL) {
        for (unsigned i = 0; i < o->program_n; i++) room.parse_line(o->program[i], NULL);
    } else {
        for (unsigned i = 0; i < sizeof(PROGRAM) / sizeof(PROGRAM[0]); i++) room.parse_line(PROGRAM[i], NULL);
    }
    float comfort = (o != NULL && o->comfort_c > 0.0f) ? o->comfort_c : 21.0f;
    for (unsigned i = 0; o != NULL && i < 3; i++) {
        if (o->model_lines[i] != NULL) room.parse_line(o->model_lines[i], NULL);
    }

    house hs;
    if (o == NULL) {
        house_init(&hs, 1.0f / 18.0f, 3.2f, 35.0f, 18.0f);
    } else {
        g_rng = (o->seed != 0U) ? o->seed : 12345u;  // each v0.2 scenario: its own fixed sequence
        house_init(&hs, o->k, o->p, o->tau, 18.0f);
        hs.two_node = o->two_node;
        hs.k_am = o->k_am;
        hs.k_ma = o->k_ma;
        hs.k_me = o->k_me;
        hs.dhw_mid = o->dhw_mid;
    }
    int false_win_min = 0;
    int win_after_restart = 0;
    int since_real_win = 100000;
    int anomaly_min = 0;

    memset(m, 0, sizeof(*m));
    m->ret_err = NAN;
    m->win_delay = -1;
    m->report_days = days - report_from_day;
    float reads[10];
    int read_head = 0, read_n = 0;
    for (int i = 0; i < 10; i++) reads[i] = 18.0f;
    uint32_t mono0 = 1700000000u;
    int out = 0;
    int last_out = 0;
    int on_len = 0;
    float seg_sp = -100.0f, seg_max = -100.0f;
    int seg_len = 0, cold_off = 0;
    int win_len = (o != NULL && o->win_len > 0) ? o->win_len : 15;
    uint32_t gust_rng = 99u + ((o != NULL) ? o->seed + static_cast<uint32_t>(o->win_min) : 0u);
    int gust_left = 0;
    float gust = 1.0f;
    int last_off = -1000, up_at = -1000;
    bool gap = false;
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
        bool day_out = (o != NULL && o->away_day > 0 && day == o->away_day && mod >= 8 * 60 && mod < o->away_ret_min);
        if (away || day_out) q = 0.0f;  // nobody at home
        if (day_out && mod == 8 * 60) {
            room.set_away_until(static_cast<uint8_t>(o->away_ret_min / 60), static_cast<uint8_t>(o->away_ret_min % 60),
                                16.0f, o->away_ret_temp);
        }
        if (o != NULL && o->flow_c > 0.0f) hs.flow_c = o->flow_c;
        if (o != NULL && o->flow2_c > 0.0f && day >= o->flow2_day) hs.flow_c = o->flow2_c;
        if (o != NULL && o->daily_ovr && mod == 8 * 60 + 35) room.set_override_for(comfort, 100);
        if (o != NULL && o->ovr_day > 0 && day == o->ovr_day && mod == 8 * 60 + 30) {
            room.set_override_for(comfort + 0.3f, 60);
        }
        if (o != NULL && o->away_day > 0 && day == o->away_day && mod == o->away_ret_min) {
            m->ret_err = hs.t - (o->away_ret_temp - 0.5f);
        }
        if (vac_from >= 0 && day == vac_from && mod == 8 * 60) {
            // vacation until day vac_to 17:30, keeping 16 °C
            room.set_vacation(mono0 + static_cast<uint32_t>(vac_to * 1440 + 17 * 60 + 30) * 60u, 16.0f);
        }

        hs.window_k = 0.0f;
        bool win = o != NULL && o->win_k > 0.0f && day == o->win_day && mod >= o->win_min && mod < o->win_min + win_len;
        if (win) {
            if (o->win_gust && gust_left-- <= 0) {
                gust_rng = gust_rng * 1103515245u + 12345u;
                gust_left = 1 + static_cast<int>((gust_rng >> 16) % 6u);
                gust_rng = gust_rng * 1103515245u + 12345u;
                float r = static_cast<float>((gust_rng >> 16) & 0x7FFF) / 32767.0f;
                gust = (r < 0.35f) ? 0.1f : 0.5f + r;
            }
            hs.window_k = o->win_k * gust;
        }
        if (window_event && day == 9 && mod >= 7 * 60 + 40 && mod < 7 * 60 + 55) hs.window_k = 2.5f;

        // plant: 6 sub-steps of 10 s; the probe is read every 30 s (DS18B20 quantisation)
        bool blocked = false;
        for (int s = 0; s < 6; s++) {
            house_step(&hs, out, te, q, 1.0f / 6.0f);
            blocked = blocked || hs.blocked;
            if (s == 2 || s == 5) {
                float read = hs.t + ((o != NULL && o->noise_c > 0.0f) ? o->noise_c * gauss() : 0.0f);
                reads[read_head] = floorf(read / 0.0625f + 0.5f) * 0.0625f;
                read_head = (read_head + 1) % 10;
                if (read_n < 10) read_n++;
            }
        }
        int mode_in = (o != NULL) ? o->input_mode : 0;
        float meas = reads[(read_head + 9) % 10];
        if (mode_in == 1 || mode_in == 2) {
            int n = (mode_in == 1) ? 2 : 10;
            if (n > read_n) n = read_n;
            float sum = 0.0f;
            for (int i = 1; i <= n; i++) sum += reads[(read_head + 10 - i) % 10];
            meas = sum / static_cast<float>(n);
        } else if (mode_in == 3 && (minute_abs % 97 == 50 || (minute_abs % 97 == 51 && (minute_abs / 97) % 4 == 0))) {
            meas = NAN;  // reading lost (CRC error, bus noise): one minute, sometimes two in a row
        }
        SMART_THERMAL_Time tm;
        tm.mono_s = mono0 + static_cast<uint32_t>(minute_abs) * 60u;
        tm.dow = static_cast<uint8_t>(dow);
        tm.minute_of_day = static_cast<uint16_t>(mod);
        tm.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
        SMART_THERMAL_Inputs in = smart_thermal_make_inputs(tm, meas, use_ext ? te : NAN);
        if (o != NULL && o->probes) {
            in.t_flow = hs.flow;
            in.t_return = hs.ret;
        }
        if (o != NULL && o->block_signal) in.heat_blocked = blocked ? 1 : 0;
        if (o != NULL && day == o->restart_day && mod == o->restart_min) {
            // reboot: a new object, model and program restored from the portable export
            uint8_t mb[SMART_THERMAL_MODEL_BIN_SIZE];
            uint8_t pb[SMART_THERMAL_PROGRAM_BIN_MAX];
            size_t lm = room.export_model_bin(mb, sizeof(mb));
            size_t lp = room.export_program_bin(pb, sizeof(pb));
            smart_thermal_room fresh;
            fresh.begin(&cfg);
            CHECK(fresh.import_model_bin(mb, lm) == SMART_THERMAL_OK, "restart model");
            CHECK(fresh.import_program_bin(pb, lp) == SMART_THERMAL_OK, "restart program");
            room = fresh;
            printf("  restart day %d %02d:%02d (T %.2f, radiators h %.2f)\n", day, mod / 60, mod % 60, hs.t, hs.h);
        }
        out = room.update(in);
        if (win && m->win_delay >= 0) {
            m->win_open_min++;
            if (out) m->win_open_on++;
        }
        if (o != NULL && o->win_k > 0.0f && day == o->win_day && mod >= o->win_min + win_len &&
            mod < o->win_min + win_len + 40 && room.is_window_open()) {
            m->win_tail++;
        }
        if (win && m->win_delay < 0 && room.is_window_open()) m->win_delay = mod - o->win_min + 1;
        since_real_win = (hs.window_k > 0.0f) ? 0 : since_real_win + 1;
        if (room.is_anomaly()) anomaly_min++;
        if (room.is_window_open() && since_real_win > 60) {
            false_win_min++;
            if (o != NULL && day == o->restart_day && mod >= o->restart_min && mod < o->restart_min + 120) {
                win_after_restart++;
            }
        }
        {
            // setpoint periods: was the setpoint reached, or was the heating on until the end?
            float sp_now = room.get_setpoint();
            if (fabsf(sp_now - seg_sp) > 0.05f) {
                if (seg_len >= 30 && seg_sp > 6.0f && seg_max < seg_sp - 0.1f && last_out == 0 &&
                    day >= report_from_day) {
                    m->unreached++;
                }
                gap = false;
                if (sp_now > seg_sp && seg_sp > 0.0f && day >= report_from_day) {
                    m->ups++;
                    up_at = minute_abs;
                    gap = last_out == 0 && minute_abs - last_off <= 30;
                }
                seg_sp = sp_now;
                seg_max = hs.t;
                seg_len = 0;
            }
            seg_len++;
            if (hs.t > seg_max) seg_max = hs.t;
            cold_off = (hs.t < sp_now - 0.3f && out == 0 && hs.window_k == 0.0f) ? cold_off + 1 : 0;
            if (cold_off > m->cold_off_max && day >= report_from_day) m->cold_off_max = cold_off;
        }
        if (out && !last_out && gap && minute_abs - up_at <= 30) {
            m->pauses++;
            gap = false;
        }
        if (!out && last_out) last_off = minute_abs;
        if (out && day >= report_from_day) m->on_min++;
        if (out && !last_out) m->cycles++;
        if (out) {
            on_len++;
        } else {
            if (last_out && on_len <= 3 && day >= report_from_day) {
                m->short_on++;
            }
            on_len = 0;
        }
        last_out = out;

        if (day >= report_from_day) {
            // arrival at the start of each comfort period (setpoint jumps up)
            bool start = (dow < 5 && (mod == 6 * 60 + 30 || mod == 17 * 60 + 30)) || (dow >= 5 && mod == 8 * 60);
            if (start && room.get_setpoint() < comfort - 0.1f) start = false;  // vacation: no comfort period
            if (start) {
                float err = hs.t - (comfort - 0.5f);
                if (vac_to >= 0 && day == vac_to && mod == 17 * 60 + 30) {
                    printf("  return from vacation: arrival %.2f (err %+.2f)\n", hs.t, err);
                }
                m->arr_err_sum += fabsf(err);
                m->arr_err_signed += err;
                m->arr_n++;
                if (fabsf(err) > m->arr_err_max) m->arr_err_max = fabsf(err);
                if (fabsf(err) > 0.6f && !quiet) {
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
                if (over_this_period > 0.5f && over_this_period < 0.52f && !quiet) {
                    printf("  overshoot day %d %02d:%02d T %.2f sp %.1f\n", day, mod / 60, mod % 60, hs.t, sp);
                }
            }
            if (mod == 0) {
                if (over_this_period > m->over_max) m->over_max = over_this_period;
                over_this_period = 0.0f;
            }
        }
        if (mod == 23 * 60 && !quiet) {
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
    if (m->arr_n > 0 && !quiet) {
        printf("  arrival |err| mean %.2f max %.2f (signed mean %+.2f) over %d starts, max overshoot %.2f, cycles %d\n",
               m->arr_err_sum / m->arr_n, m->arr_err_max, m->arr_err_signed / m->arr_n, m->arr_n, m->over_max,
               m->cycles);
    }
    m->false_win_min = false_win_min;
    m->win_after_restart = win_after_restart;
    m->anom_min = anomaly_min;
    if (o != NULL && !quiet) printf("  anomaly or learning hold: %d of %d minutes\n", anomaly_min, days * 1440);
    if (false_win_min > 0 && !quiet) printf("  false window minutes: %d (after restart: %d)\n", false_win_min, win_after_restart);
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
    // format 1 (development builds before 0.1.0): no flow/return regime, still read
    uint8_t f1[SMART_THERMAL_MODEL_BIN_SIZE];
    memcpy(f1, a, 56);                  // header + 13 floats
    memcpy(f1 + 56, a + 64, 24);        // profile, without the two regime floats
    f1[2] = 1;
    uint16_t c1 = smart_thermal_crc16(0xFFFFU, f1, 80);
    f1[80] = static_cast<uint8_t>(c1 & 0xFFU);
    f1[81] = static_cast<uint8_t>(c1 >> 8);
    smart_thermal_room old;
    CHECK(old.import_model_bin(f1, 82) == SMART_THERMAL_OK, "model bin format 1 read");
    CHECK(fabsf(old.get_heating_power() - room.get_heating_power()) < 1e-4f, "format 1 P");
    CHECK(!smart_thermal_is_valid(old.get_return_regime_c()), "format 1: regime unknown");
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
    CHECK(fabsf(other3.get_heating_power() - SMART_THERMAL_POWER_MAX_C_H) < 0.001f, "P clamped");
    CHECK(fabsf(other3.get_radiator_time_constant_min() - 40.0f) < 0.001f, "tau set");
    CHECK(fabsf(other3.get_house_time_constant_h() - room.get_house_time_constant_h()) < 0.01f, "Th kept");
    CHECK(other3.parse_line("M P=abc", &pos) == SMART_THERMAL_ERR_SYNTAX && pos == 4, "syntax pos %u", pos);
    CHECK(fabsf(other3.get_heating_power() - SMART_THERMAL_POWER_MAX_C_H) < 0.001f, "atomic on error");
    CHECK(other3.parse_line("Q 1 2", &pos) == SMART_THERMAL_OK, "short Q");
    CHECK(other3.parse_line("M Tf=58.5 Tr=nan", &pos) == SMART_THERMAL_OK, "M with regime");
    CHECK(fabsf(other3.get_flow_regime_c() - 58.5f) < 1e-4f && !smart_thermal_is_valid(other3.get_return_regime_c()),
          "regime keys");
}

/* house plant matching the library defaults, for pulse tests */
static void pulse_run(smart_thermal_room& room, bool sensors, bool boiler_fires, int* on_minutes) {
    house hs;
    house_init(&hs, 1.0f / 25.0f, 2.0f, 25.0f, 20.0f);
    hs.delay_min = 5.0f;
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

    // learned return regime (design §18.2): stop at 90 % of the return rise (20 -> 50 C)
    smart_thermal_room r4;
    r4.begin(&cfg);
    r4.parse_line("M Tf=60 Tr=50", NULL);
    pulse_run(r4, true, true, &on);
    printf("  return at 90 %% of the regime: %d min\n", on);
    CHECK(on >= 7 && on <= 10, "pulse on the return regime ~8-9 min: %d", on);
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

/* v0.2 design (§18.10): scenarios run on the current library first, numbers only.
 * Thresholds are agreed after the first results. */
static void report_params(const smart_thermal_room& room) {
    printf("  learned: 1/k %.2f h, P %.2f, tau %.1f, L %.1f, conf %u%%, mode %u, flow/return regime %.1f/%.1f\n",
           room.get_house_time_constant_h(), room.get_heating_power(), room.get_radiator_time_constant_min(),
           room.get_boiler_delay_min(), room.get_model_confidence(), room.get_mode(), room.get_flow_regime_c(),
           room.get_return_regime_c());
}

static sim_opts base_opts() {
    sim_opts o;
    memset(&o, 0, sizeof(o));
    o.k = 1.0f / 18.0f;
    o.p = 3.2f;
    o.tau = 35.0f;
    o.restart_day = -1;
    return o;
}

static void test_v02_scenarios() {
    metrics m;
    smart_thermal_room room;

    // 1. fast room (internal insulation): 1/k 2.5 h, strong radiators, tau 11 min
    sim_opts f = base_opts();
    f.k = 1.0f / 2.5f;
    f.p = 12.0f;
    f.tau = 11.0f;
    run_house("v0.2: fast room (1/k 2.5 h, P 12, tau 11)", 28, true, 6.0f, false, 14, &m, &room, -1, -1, &f);
    report_params(room);
    f.window_off = true;
    run_house("v0.2: fast room, window detection off", 28, true, 6.0f, false, 14, &m, &room, -1, -1, &f);
    report_params(room);
    f.window_off = false;
    f.init_house_tau_h = 3.0f;
    run_house("v0.2: fast room, initial 1/k 3 h", 28, true, 6.0f, false, 14, &m, &room, -1, -1, &f);
    report_params(room);
    f.window_off = true;
    run_house("v0.2: fast room, initial 1/k 3 h, window detection off", 28, true, 6.0f, false, 14, &m, &room, -1,
              -1, &f);
    report_params(room);

    // 2. two time constants: light air node on a heavier mass node (3x), sensor reads the air.
    //    Same overall behaviour as the reference house (1/k ~ 18 h, P ~ 3.2 on the whole room),
    //    but the air follows the radiators within ~15 min and the mass in hours.
    sim_opts t = base_opts();
    t.two_node = true;
    t.k = 0.05f;      // air -> outdoor
    t.k_am = 3.0f;    // air <-> mass, air side
    t.k_ma = 1.0f;    // mass side (mass 3x the air)
    t.k_me = 0.057f;  // mass -> outdoor
    t.p = 12.8f;      // on the air node (3.2 x 4)
    run_house("v0.2: two time constants (air + mass)", 28, true, 6.0f, false, 14, &m, &room, -1, -1, &t);
    report_params(room);

    // 3. reboot in the middle of the day, during preheat and while coasting
    sim_opts r = base_opts();
    r.restart_day = 16;
    r.restart_min = 6 * 60 + 10;  // preheat for the 06:30 comfort period
    run_house("v0.2: reboot during preheat (day 16 06:10)", 21, true, 6.0f, false, 14, &m, &room, -1, -1, &r);
    r.restart_min = 23 * 60;      // night setback just started, radiators warm
    run_house("v0.2: reboot while coasting (day 16 23:00)", 21, true, 6.0f, false, 14, &m, &room, -1, -1, &r);

    // 4. flow/return probes, DHW priority also in the middle of ON periods
    sim_opts w = base_opts();
    w.dhw_mid = true;
    run_house("v0.2: DHW mid-ON, no probes", 28, true, 6.0f, false, 14, &m, &room, -1, -1, &w);
    report_params(room);
    w.probes = true;
    run_house("v0.2: DHW mid-ON, flow/return probes", 28, true, 6.0f, false, 14, &m, &room, -1, -1, &w);
    report_params(room);
}

/* Sweeps of design §18.8 and §18.9.1: one line per case with the default random sequence
 * (report); the cases inside the supported range are then checked over SEEDS runs (§5.7). */
static void sweep_line(const char* name, const metrics& m, const smart_thermal_room& r) {
    printf("  %-24s arr %.2f/%.2f (%+.2f) over %.2f | 1/k %5.1f P %5.2f tau %4.1f conf %3u%% | win %5d anom %5d\n",
           name, m.arr_err_sum / m.arr_n, m.arr_err_max, m.arr_err_signed / m.arr_n, m.over_max,
           r.get_house_time_constant_h(), r.get_heating_power(), r.get_radiator_time_constant_min(),
           r.get_model_confidence(), m.false_win_min, m.anom_min);
}

static float sweep_power(float k) {
    float p = k * 23.0f / 0.75f;
    return (p > 3.2f) ? p : 3.2f;
}

/* Acceptance criteria of design §5.7: a single run is not enough, the maximum arrival error
 * over 24 starts depends on the trajectory (random sequence, math library of the platform).
 * Each checked case runs with SEEDS random sequences; criteria on the median, plus a bound on
 * the worst run. */
static const unsigned SEEDS = 8;
static const uint32_t SEED_LIST[SEEDS] = {12345u, 1u, 2u, 3u, 4u, 5u, 6u, 7u};

struct seed_stats {
    float arr_mean, arr_max, over, th_ratio, p, tau, l, ret_err;  // medians (ret_err: |error| at the return)
    float worst_arr_max, worst_over, worst_ret_err;
    int worst_win;
    int anom;  // median minutes of anomaly or learning hold
    float short_day, worst_short_day;  // ON periods of at most 3 min per day: median, worst
    int worst_unreached, worst_cold_off;
    int ups, pauses;  // sums over the runs
    unsigned sensor[3];  // runs per final SMART_THERMAL_SensorCheck
    float ratio_min, ratio_max;
    float on_h_day;   // mean
};

static float median_of(float* v, unsigned n) {
    for (unsigned i = 1; i < n; i++) {  // insertion sort, n is small
        float x = v[i];
        unsigned j = i;
        while (j > 0 && v[j - 1] > x) {
            v[j] = v[j - 1];
            j--;
        }
        v[j] = x;
    }
    return (n % 2U == 1U) ? v[n / 2U] : 0.5f * (v[n / 2U - 1U] + v[n / 2U]);
}

static seed_stats run_seeds(const char* name, sim_opts o, float true_tau_h) {
    float am[SEEDS], ax[SEEDS], ov[SEEDS], th[SEEDS], pp[SEEDS], ta[SEEDS], ll[SEEDS], re[SEEDS], an[SEEDS], sh[SEEDS];
    seed_stats st;
    memset(&st, 0, sizeof(st));
    for (unsigned i = 0; i < SEEDS; i++) {
        metrics m;
        smart_thermal_room room;
        o.seed = SEED_LIST[i];
        run_house(NULL, 28, true, 6.0f, false, 14, &m, &room, -1, -1, &o);
        am[i] = m.arr_err_sum / static_cast<float>(m.arr_n);
        ax[i] = m.arr_err_max;
        ov[i] = m.over_max;
        th[i] = room.get_house_time_constant_h() / true_tau_h;
        pp[i] = room.get_heating_power();
        ta[i] = room.get_radiator_time_constant_min();
        ll[i] = room.get_boiler_delay_min();
        re[i] = smart_thermal_is_valid(m.ret_err) ? fabsf(m.ret_err) : 0.0f;
        an[i] = static_cast<float>(m.anom_min);
        sh[i] = static_cast<float>(m.short_on) / static_cast<float>(m.report_days);
        if (sh[i] > st.worst_short_day) st.worst_short_day = sh[i];
        if (m.unreached > st.worst_unreached) st.worst_unreached = m.unreached;
        if (m.cold_off_max > st.worst_cold_off) st.worst_cold_off = m.cold_off_max;
        st.sensor[room.get_sensor_check()]++;
        float ratio = room.get_sensor_ratio();
        if (smart_thermal_is_valid(ratio)) {
            if (st.ratio_max == 0.0f || ratio < st.ratio_min) st.ratio_min = ratio;
            if (ratio > st.ratio_max) st.ratio_max = ratio;
        }
        st.ups += m.ups;
        st.pauses += m.pauses;
        st.on_h_day += static_cast<float>(m.on_min) / (60.0f * static_cast<float>(m.report_days) * SEEDS);
        if (re[i] > st.worst_ret_err) st.worst_ret_err = re[i];
        if (ax[i] > st.worst_arr_max) st.worst_arr_max = ax[i];
        if (ov[i] > st.worst_over) st.worst_over = ov[i];
        if (m.false_win_min > st.worst_win) st.worst_win = m.false_win_min;
    }
    st.arr_mean = median_of(am, SEEDS);
    st.arr_max = median_of(ax, SEEDS);
    st.over = median_of(ov, SEEDS);
    st.th_ratio = median_of(th, SEEDS);
    st.p = median_of(pp, SEEDS);
    st.tau = median_of(ta, SEEDS);
    st.l = median_of(ll, SEEDS);
    st.ret_err = median_of(re, SEEDS);
    st.anom = static_cast<int>(median_of(an, SEEDS));
    st.short_day = median_of(sh, SEEDS);
    printf("  %-24s median of %u: arr %.2f/%.2f over %.2f | 1/k %5.1f P %5.2f tau %4.1f L %4.1f | worst max %.2f "
           "win %d anom %d | short/day %.2f (worst %.2f) unreached %d cold-off %d min | "
           "pauses %d/%d on %.2f h/day\n",
           name, SEEDS, st.arr_mean, st.arr_max, st.over, st.th_ratio * true_tau_h, st.p, st.tau, st.l,
           st.worst_arr_max, st.worst_win, st.anom, st.short_day, st.worst_short_day, st.worst_unreached,
           st.worst_cold_off, st.pauses, st.ups, st.on_h_day);
    return st;
}

/* design §6.2 and §19: no short ON periods, every setpoint period reached or heated until its end */
static void short_check(const char* name, const seed_stats& st) {
    CHECK(st.short_day <= 0.2f && st.worst_short_day <= 0.5f, "%s: short ON periods per day %.2f (worst %.2f)", name,
          st.short_day, st.worst_short_day);
    CHECK(st.worst_unreached == 0, "%s: setpoint periods never reached %d", name, st.worst_unreached);
}

static void sweep_check(const char* name, const seed_stats& st, float true_tau_rad = 35.0f) {
    CHECK(st.th_ratio > 0.75f && st.th_ratio < 1.25f, "%s: median 1/k ratio %.2f", name, st.th_ratio);
    CHECK(st.tau > 0.75f * true_tau_rad && st.tau < 1.25f * true_tau_rad, "%s: median tau %.1f (true %.0f)", name,
          st.tau, true_tau_rad);
    CHECK(st.arr_mean <= 0.25f && st.arr_max <= 0.6f, "%s: median arrival %.2f/%.2f", name, st.arr_mean,
          st.arr_max);
    CHECK(st.worst_arr_max <= 1.0f, "%s: worst arrival max %.2f", name, st.worst_arr_max);
    CHECK(st.worst_win == 0, "%s: false window minutes %d", name, st.worst_win);
    short_check(name, st);
}

/* Large program steps (15 -> 20 C) in slow and fast rooms (design §18.10) */
static const char* PROGRAM_STEP[] = {
    "L Comfort 20.0",
    "L Low 15.0",
    "D Mon-Fri 06:30=Comfort 08:30=Low 17:30=Comfort 22:30=Low",
    "D Sat-Sun 08:00=Comfort 23:00=Low",
};

static void test_program_step() {
    metrics m;
    smart_thermal_room room;
    char name[64];
    printf("[program 15 -> 20 C: slow and fast rooms]\n");
    struct step_case {
        float tau_h, tau_rad, p;
        bool probes;
        bool checked;  // inside the supported range of design §5.7, checked over SEEDS runs
    };
    const step_case cs[] = {
        // supported range from 10 h (design §5.7); below it reported, not checked
        {18.0f, 35.0f, 0.0f, false, true}, {10.0f, 35.0f, 0.0f, false, true}, {8.0f, 35.0f, 0.0f, false, false},
        {5.0f, 35.0f, 0.0f, false, false},
        {5.0f, 35.0f, 0.0f, true, false},  {3.0f, 35.0f, 0.0f, true, false}, {3.0f, 35.0f, 0.0f, false, false},
        {2.5f, 11.0f, 12.0f, true, false}, {2.5f, 11.0f, 12.0f, false, false},
    };
    for (unsigned i = 0; i < sizeof(cs) / sizeof(cs[0]); i++) {
        sim_opts o = base_opts();
        o.k = 1.0f / cs[i].tau_h;
        o.p = (cs[i].p > 0.0f) ? cs[i].p : sweep_power(o.k);
        o.tau = cs[i].tau_rad;
        o.probes = cs[i].probes;
        o.program = PROGRAM_STEP;
        o.program_n = sizeof(PROGRAM_STEP) / sizeof(PROGRAM_STEP[0]);
        o.comfort_c = 20.0f;
        run_house(NULL, 28, true, 6.0f, false, 14, &m, &room, -1, -1, &o);
        snprintf(name, sizeof(name), "1/k %4.1f h tau %2.0f%s", cs[i].tau_h, cs[i].tau_rad,
                 cs[i].probes ? " probes" : "");
        sweep_line(name, m, room);
        if (cs[i].checked) {
            seed_stats st = run_seeds(name, o, cs[i].tau_h);
            CHECK(st.arr_mean <= 0.25f && st.arr_max <= 0.6f, "%s: median step arrival %.2f/%.2f", name,
                  st.arr_mean, st.arr_max);
            CHECK(st.worst_arr_max <= 1.0f, "%s: worst step arrival max %.2f", name, st.worst_arr_max);
            CHECK(st.over <= 0.5f, "%s: median step overshoot %.2f", name, st.over);
            short_check(name, st);
            CHECK(st.worst_win == 0, "%s: step false windows %d", name, st.worst_win);
        }
    }
}

static void test_sweeps() {
    metrics m;
    smart_thermal_room room;
    char name[64];
    // radiators sized for the coldest hour of the run (Te ~ -2 C): h 0.75 keeps 21 C
    printf("[sweep: single node, 1/k decreasing; tau 35, P sized for Te -2 C]\n");
    const float tk[] = {50.0f, 30.0f, 18.0f, 12.0f, 10.0f, 8.0f, 6.0f, 5.0f, 4.0f, 3.0f, 2.0f};
    for (unsigned i = 0; i < sizeof(tk) / sizeof(tk[0]); i++) {
        sim_opts o = base_opts();
        o.k = 1.0f / tk[i];
        o.p = sweep_power(o.k);
        // a slow and a medium house (design §19): weak radiators
        if (tk[i] == 50.0f) {
            o.p = 1.3f;
            o.tau = 26.0f;
        }
        if (tk[i] == 30.0f) {
            o.p = 2.0f;
            o.tau = 25.0f;
        }
        run_house(NULL, 28, true, 6.0f, false, 14, &m, &room, -1, -1, &o);
        snprintf(name, sizeof(name), "1/k %4.1f h P %4.1f", tk[i], o.p);
        sweep_line(name, m, room);
        if (tk[i] >= 10.0f) sweep_check(name, run_seeds(name, o, tk[i]), o.tau);  // supported range (design §5.7)
    }
    printf("[sweep: single node with flow/return probes]\n");
    const float tkp[] = {18.0f, 10.0f, 8.0f, 6.0f, 5.0f, 4.0f, 3.0f, 2.0f};
    for (unsigned i = 0; i < sizeof(tkp) / sizeof(tkp[0]); i++) {
        sim_opts o = base_opts();
        o.k = 1.0f / tkp[i];
        o.p = sweep_power(o.k);
        o.probes = true;
        run_house(NULL, 28, true, 6.0f, false, 14, &m, &room, -1, -1, &o);
        snprintf(name, sizeof(name), "1/k %4.1f h probes", tkp[i]);
        sweep_line(name, m, room);
        printf("    L %.1f, regime %.1f/%.1f\n", room.get_boiler_delay_min(), room.get_flow_regime_c(),
               room.get_return_regime_c());
        if (tkp[i] >= 10.0f) sweep_check(name, run_seeds(name, o, tkp[i]));  // same range as without probes
    }
    printf("[sweep: two nodes, overall 1/k 18 h, P 3.2; light share and exchange time]\n");
    const float as[] = {0.5f, 0.25f, 0.1f};
    const float tcs[] = {120.0f, 60.0f, 20.0f, 10.0f};
    for (unsigned i = 0; i < 3; i++) {
        for (unsigned j = 0; j < 4; j++) {
            float a = as[i];
            sim_opts o = base_opts();
            float g = 1.0f / 18.0f;
            o.two_node = true;
            o.k_am = 60.0f / tcs[j];
            o.k_ma = o.k_am * a / (1.0f - a);
            o.k = 0.3f * g / a;
            o.k_me = 0.7f * g / (1.0f - a);
            o.p = 3.2f / a;
            run_house(NULL, 28, true, 6.0f, false, 14, &m, &room, -1, -1, &o);
            snprintf(name, sizeof(name), "light %2.0f%% exch %3.0f min", a * 100.0f, tcs[j]);
            sweep_line(name, m, room);
        }
    }
}

/* Levels never preheated (design §18.6) */
static int nopre_run(bool nopre, int* first_on_min, int* announced) {
    smart_thermal_room room;
    SMART_THERMAL_Config cfg;
    smart_thermal_default_config(&cfg);
    cfg.t_flow_c = 60.0f;
    room.begin(&cfg);
    room.parse_line(nopre ? "L Rientro 20 nopre" : "L Rientro 20", NULL);
    room.parse_line("L Low 16", NULL);
    room.parse_line("D All 00:00=Low 18:00=Rientro 22:00=Low", NULL);
    room.parse_line("M Th=18 P=3.2 tau=35 L=3 Ld=1", NULL);  // trusted model: full mode
    room.parse_line("W k=80 P=60 tau=100 L=100", NULL);
    house hs;
    house_init(&hs, 1.0f / 18.0f, 3.2f, 35.0f, 16.5f);
    int out = 0;
    *first_on_min = -1;
    *announced = -1;
    SMART_THERMAL_Time tm;
    tm.dow = SMART_THERMAL_WED;
    tm.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
    for (int m = 12 * 60; m < 19 * 60; m++) {
        tm.mono_s = 100000u + static_cast<uint32_t>(m) * 60u;
        tm.minute_of_day = static_cast<uint16_t>(m);
        for (int s = 0; s < 6; s++) house_step(&hs, out, 5.0f, 0.0f, 1.0f / 6.0f);
        out = room.update(smart_thermal_make_inputs(tm, floorf(hs.t / 0.0625f + 0.5f) * 0.0625f, 5.0f));
        // first minute of preheat (regulation on the 16 C level does not count)
        if (*first_on_min < 0 && room.get_state() == SMART_THERMAL_STATE_PREHEAT) *first_on_min = m;
        if (m == 17 * 60) *announced = room.get_preheat_start_in_min();
    }
    return out;
}

static void test_nopre() {
    printf("[levels without preheat]\n");
    smart_thermal_room room;
    uint8_t pos = 0;
    CHECK(room.parse_line("L Rientro 17.5 nopre", &pos) == SMART_THERMAL_OK, "nopre parse");
    CHECK(room.parse_line("L Comfort 21", &pos) == SMART_THERMAL_OK, "level");
    CHECK(room.get_level_flags(0) == SMART_THERMAL_LEVEL_NOPRE && room.get_level_flags(1) == 0, "flags");
    CHECK(room.parse_line("L Eco 17 nopreX", &pos) == SMART_THERMAL_ERR_SYNTAX, "nopre syntax");
    room.parse_line("D All 06:00=Comfort 16:50=Rientro 22:00=Comfort", NULL);
    g_print[0] = '\0';
    room.print_program(collect);
    CHECK(strstr(g_print, "L Rientro 17.5 nopre") != NULL && strstr(g_print, "L Comfort 21.0\n") != NULL,
          "nopre printed");
    // binary round trip (format 2) and format 1 (no flags byte) still read
    uint8_t pb[SMART_THERMAL_PROGRAM_BIN_MAX];
    size_t lp = room.export_program_bin(pb, sizeof(pb));
    smart_thermal_room r2;
    CHECK(r2.import_program_bin(pb, lp) == SMART_THERMAL_OK && r2.get_level_flags(0) == SMART_THERMAL_LEVEL_NOPRE,
          "nopre binary");
    uint8_t f1[SMART_THERMAL_PROGRAM_BIN_MAX];
    size_t n1 = 0;
    for (size_t i = 0; i < 5; i++) f1[n1++] = pb[i];  // header + level count
    size_t at = 5;
    for (uint8_t l = 0; l < pb[4]; l++) {               // name, temp; drop the flags byte
        for (size_t i = 0; i < SMART_THERMAL_NAME_LEN + 2U; i++) f1[n1++] = pb[at++];
        at++;
    }
    while (at < lp - 2U) f1[n1++] = pb[at++];
    f1[2] = 1;
    uint16_t c1 = smart_thermal_crc16(0xFFFFU, f1, n1);
    f1[n1++] = static_cast<uint8_t>(c1 & 0xFFU);
    f1[n1++] = static_cast<uint8_t>(c1 >> 8);
    smart_thermal_room r3;
    CHECK(r3.import_program_bin(f1, n1) == SMART_THERMAL_OK && r3.get_level_flags(0) == 0U &&
              fabsf(r3.get_setpoint_at(SMART_THERMAL_MON, 17 * 60) - 17.5f) < 0.01f,
          "program format 1 read");
    CHECK(room.parse_line("L Rientro 17.5", &pos) == SMART_THERMAL_OK && room.get_level_flags(0) == 0U,
          "a full L line clears the flag");

    // behaviour: 16 -> 20 C at 18:00
    int on_pre = 0, ann_pre = 0, on_nopre = 0, ann_nopre = 0;
    nopre_run(false, &on_pre, &ann_pre);
    nopre_run(true, &on_nopre, &ann_nopre);
    printf("  preheat starts: normal %02d:%02d (announced at 17:00: %d min), nopre %d (announced %d)\n",
           on_pre / 60, on_pre % 60, ann_pre, on_nopre, ann_nopre);
    CHECK(on_pre > 0 && on_pre < 18 * 60, "normal level preheated");
    CHECK(on_nopre < 0, "nopre level never preheated");
    CHECK(ann_nopre == -1, "nopre: no preheat announced");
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

/* ------------------------------------------------------------------------- */
/* 4. Return temperature, room input, heat source blocked (design §3, §8)     */
/* ------------------------------------------------------------------------- */

struct clk {
    uint32_t mono;
    int mow;  // minute of the week, Monday 00:00 = 0
};

static uint8_t clk_step(smart_thermal_room& room, clk* c, float t_room) {
    c->mono += 60u;
    c->mow = (c->mow + 1) % (7 * 1440);
    SMART_THERMAL_Time tm;
    tm.mono_s = c->mono;
    tm.dow = static_cast<uint8_t>(c->mow / 1440);
    tm.minute_of_day = static_cast<uint16_t>(c->mow % 1440);
    tm.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
    return room.update(tm, t_room, 5.0f);
}

/* steps until the given minute of the week; returns the first ON minute (-1 = none) */
static int clk_run_to(smart_thermal_room& room, clk* c, int mow_end, float t_room) {
    int first_on = -1;
    while (c->mow != mow_end) {
        if (clk_step(room, c, t_room) != 0U && first_on < 0) first_on = c->mow;
    }
    return first_on;
}

static void test_return_temp() {
    printf("[return temperature after a day out or a vacation]\n");
    const int TUE = 1440;
    smart_thermal_room room;
    for (unsigned i = 0; i < sizeof(PROGRAM) / sizeof(PROGRAM[0]); i++) room.parse_line(PROGRAM[i], NULL);
    clk c = {100000u, TUE + 10 * 60 - 1};
    clk_step(room, &c, 16.0f);  // Tue 10:00, Eco

    // day out until 23:00 (program: Night from 22:30), back at 20.5 C
    room.set_away_until(23, 0, 16.0f, 20.5f);
    clk_step(room, &c, 16.0f);
    CHECK(fabsf(room.get_setpoint() - 16.0f) < 0.01f, "away %.1f", room.get_setpoint());
    SMART_THERMAL_OverrideInfo oi;
    room.get_override_info(&oi);
    CHECK(oi.type == SMART_THERMAL_OVERRIDE_AWAY && fabsf(oi.return_temp_c - 20.5f) < 0.01f, "away info return %.1f",
          oi.return_temp_c);
    SMART_THERMAL_Change ch;
    CHECK(room.get_next_change(&ch) && ch.in_min == 23 * 60 - (10 * 60 + 1) && fabsf(ch.temp_c - 20.5f) < 0.01f,
          "next change %u min to %.1f", ch.in_min, ch.temp_c);
    int on = clk_run_to(room, &c, TUE + 23 * 60 - 1, 16.5f);
    clk_step(room, &c, 16.5f);  // 23:00
    printf("  day out: preheat from %02d:%02d, at 23:00 setpoint %.1f\n", (on % 1440) / 60, on % 60,
           room.get_setpoint());
    CHECK(on > TUE + 18 * 60 && on < TUE + 23 * 60, "preheat before the return");
    CHECK(fabsf(room.get_setpoint() - 20.5f) < 0.01f, "return temperature %.1f", room.get_setpoint());
    room.get_override_info(&oi);
    CHECK(oi.type == SMART_THERMAL_OVERRIDE_FOR && oi.remaining_min == 60, "return hold %u min", oi.remaining_min);
    CHECK(!room.is_house_empty(), "house no longer empty");
    clk_run_to(room, &c, TUE + 23 * 60 + 59, 20.5f);
    CHECK(fabsf(room.get_setpoint() - 20.5f) < 0.01f, "still return temperature at 23:59");
    clk_step(room, &c, 20.5f);  // Wed 00:00
    CHECK(fabsf(room.get_setpoint() - 18.0f) < 0.01f, "program again (Night) %.1f", room.get_setpoint());

    // vacation ending Wed 13:00 (program: Eco), back at 20 C; an older manual override is replaced
    room.set_override_manual(23.0f);
    room.set_vacation(c.mono + static_cast<uint32_t>(13 * 60) * 60u, 16.0f, 20.0f);
    uint32_t vend = 0;
    float vt = 0.0f, vr = 0.0f;
    CHECK(room.get_vacation(&vend, &vt, &vr) && fabsf(vr - 20.0f) < 0.01f, "vacation return %.1f", vr);
    clk_run_to(room, &c, 2 * 1440 + 12 * 60 + 59, 16.0f);
    CHECK(fabsf(room.get_setpoint() - 16.0f) < 0.01f, "vacation %.1f", room.get_setpoint());
    CHECK(room.get_next_change(&ch) && ch.in_min == 1 && fabsf(ch.temp_c - 20.0f) < 0.01f, "vacation next change");
    clk_step(room, &c, 16.0f);  // 13:00
    CHECK(fabsf(room.get_setpoint() - 20.0f) < 0.01f, "vacation return temperature %.1f", room.get_setpoint());
    clk_run_to(room, &c, 2 * 1440 + 14 * 60, 20.0f);
    CHECK(fabsf(room.get_setpoint() - 17.0f) < 0.01f, "program after the return hold %.1f", room.get_setpoint());

    // without a return temperature nothing changes: the older override comes back
    room.set_override_manual(23.0f);
    room.set_vacation(c.mono + 30u * 60u, 16.0f);
    clk_run_to(room, &c, 2 * 1440 + 14 * 60 + 30, 16.0f);
    CHECK(fabsf(room.get_setpoint() - 23.0f) < 0.01f, "no return temperature: override again %.1f",
          room.get_setpoint());
    room.clear_override();

    // shorter hold from the configuration
    SMART_THERMAL_Config cfg;
    room.get_config(&cfg);
    cfg.return_hold_min = 30;
    room.set_config(cfg);
    room.set_away_until(16, 0, 16.0f, 21.0f);
    clk_run_to(room, &c, 2 * 1440 + 16 * 60 + 29, 20.0f);
    CHECK(fabsf(room.get_setpoint() - 21.0f) < 0.01f, "hold 30: return temperature at 16:29");
    clk_step(room, &c, 20.0f);
    CHECK(fabsf(room.get_setpoint() - 17.0f) < 0.01f, "hold 30: program at 16:30 %.1f", room.get_setpoint());
}

/* levels instead of temperatures in overrides, day out and vacation (design §8) */
static void test_levels() {
    printf("[levels instead of temperatures]\n");
    smart_thermal_room room;
    for (unsigned i = 0; i < sizeof(PROGRAM) / sizeof(PROGRAM[0]); i++) room.parse_line(PROGRAM[i], NULL);
    clk c = {200000u, 1440 + 10 * 60 - 1};
    clk_step(room, &c, 19.0f);  // Tue 10:00, Eco 17

    CHECK(room.set_override_for("Comfort", 60), "override by level");
    clk_step(room, &c, 19.0f);
    CHECK(fabsf(room.get_setpoint() - 21.0f) < 0.01f, "level temperature %.1f", room.get_setpoint());
    SMART_THERMAL_OverrideInfo oi;
    room.get_override_info(&oi);
    CHECK(oi.level == static_cast<uint8_t>(room.find_level("Comfort")) && fabsf(oi.temp_c - 21.0f) < 0.01f,
          "info level %u", oi.level);
    room.parse_line("L Comfort 21.5", NULL);  // the linked level changes
    clk_step(room, &c, 19.0f);
    CHECK(fabsf(room.get_setpoint() - 21.5f) < 0.01f, "linked level follows %.1f", room.get_setpoint());

    CHECK(!room.set_override_manual("Nope"), "unknown level refused");
    room.get_override_info(&oi);
    CHECK(oi.type == SMART_THERMAL_OVERRIDE_FOR, "unknown level: override unchanged");
    CHECK(room.set_override_manual("off"), "OFF accepted");
    clk_step(room, &c, 19.0f);
    CHECK(fabsf(room.get_setpoint() - 5.0f) < 0.01f, "OFF = antifreeze %.1f", room.get_setpoint());
    CHECK(room.set_override_for(21, 30), "integer temperature still accepted");

    // day out at a temperature, return at a level that changes meanwhile
    CHECK(room.set_away_until(18, 0, 16.0f, "Comfort"), "away with return level");
    room.parse_line("L Comfort 20.5", NULL);
    room.get_override_info(&oi);
    CHECK(oi.type == SMART_THERMAL_OVERRIDE_AWAY && fabsf(oi.return_temp_c - 20.5f) < 0.01f &&
              oi.level == SMART_THERMAL_LEVEL_OFF && oi.return_level != SMART_THERMAL_LEVEL_OFF,
          "away info: return %.1f level %u", oi.return_temp_c, oi.return_level);

    // vacation by levels, then a new program with the levels in another order and no Eco
    CHECK(room.set_vacation(c.mono + 3600u, "Eco", "Comfort"), "vacation by levels");
    smart_thermal_room other;
    other.parse_line("L Night 18.0", NULL);
    other.parse_line("L Comfort 22.0", NULL);
    other.parse_line("D All 06:00=Comfort 22:00=Night", NULL);
    SMART_THERMAL_Program prog;
    other.get_program(&prog);
    CHECK(room.set_program(&prog) == SMART_THERMAL_OK, "program replaced");
    uint32_t end = 0;
    float vt = 0.0f, vr = 0.0f;
    uint8_t vl = 0, vrl = 0;
    room.get_vacation(&end, &vt, &vr, &vl, &vrl);
    CHECK(vrl == 1U && fabsf(vr - 22.0f) < 0.01f, "return level found by name: index %u, %.1f", vrl, vr);
    CHECK(vl == SMART_THERMAL_LEVEL_OFF && fabsf(vt - 17.0f) < 0.01f, "removed level keeps its last temperature %.1f",
          vt);
}

/* learned house: day out on day 16 until 23:30 (Night 18 C), back at 21 C */
static void test_return_physics() {
    printf("[return temperature, learned house: day out until 23:30, back at 21 C]\n");
    sim_opts o = base_opts();
    o.away_day = 16;
    o.away_ret_min = 23 * 60 + 30;
    o.away_ret_temp = 21.0f;
    seed_stats st = run_seeds("day out, return 21 C", o, 18.0f);
    printf("    arrival at the return: median |err| %.2f, worst %.2f\n", st.ret_err, st.worst_ret_err);
    CHECK(st.ret_err <= 0.6f && st.worst_ret_err <= 1.0f, "return arrival %.2f/%.2f", st.ret_err,
          st.worst_ret_err);
}

/* room input (design §3): what the sketch passes from a probe read every 30 s */
static void test_room_input() {
    printf("[room input, probe read every 30 s, reference house]\n");
    const char* names[4] = {"latest reading", "mean of 2 (1 min)", "mean of 10 (5 min)", "latest, isolated NAN"};
    seed_stats st[4];
    for (int i = 0; i < 4; i++) {
        sim_opts o = base_opts();
        o.input_mode = i;
        st[i] = run_seeds(names[i], o, 18.0f);
        if (i != 2) sweep_check(names[i], st[i]);  // the 5 min mean is reported, not checked
    }
    CHECK(st[3].arr_max <= st[0].arr_max + 0.15f, "isolated NAN: arrival %.2f vs %.2f", st[3].arr_max, st[0].arr_max);
}

/* heat source blocked (design §3): DHW priority at the start and in the middle of ON periods.
 * The signal only keeps these minutes from being taken for an anomaly or an open window;
 * learning is not touched (excluding the data made arrival or parameters worse). */
static void test_heat_blocked() {
    printf("[heat source blocked: DHW at the start and mid-ON]\n");
    for (int c = 0; c < 3; c++) {
        sim_opts o = base_opts();
        float tau_h = 18.0f;
        if (c == 2) {
            tau_h = 5.0f;  // fast room without probes: here the DHW pauses look like anomalies
            o.k = 1.0f / tau_h;
            o.p = sweep_power(o.k);
        }
        o.dhw_mid = true;
        o.probes = (c == 1);
        const char* tag = (c == 0) ? "18 h" : (c == 1) ? "18 h probes" : "5 h";
        char na[40], nb[40];
        snprintf(na, sizeof(na), "%s, no signal", tag);
        snprintf(nb, sizeof(nb), "%s, heat_blocked", tag);
        seed_stats a = run_seeds(na, o, tau_h);
        o.block_signal = true;
        seed_stats b = run_seeds(nb, o, tau_h);
        if (c < 2) {
            sweep_check(nb, b);
            CHECK(b.arr_max <= a.arr_max + 0.05f, "%s: arrival %.2f vs %.2f", tag, b.arr_max, a.arr_max);
        }
        // below the supported range the arrival varies too much between trajectories (and
        // between math libraries) for a comparison: only the anomaly minutes are checked
        CHECK(b.anom <= a.anom, "%s: anomaly %d vs %d min", tag, b.anom, a.anom);
    }
}

/* Short comfort period and one-hour override in the slow house
 * (design §19, cause 4): the room must reach S - 0.1 or heat until the end. */
static const char* PROGRAM_SHORT[] = {
    "L Comfort 20.0",
    "L Low 17.0",
    "D All 06:30=Comfort 08:00=Low 17:30=Comfort 22:30=Low",
};

static void test_short_period() {
    printf("[slow house (1/k 50 h, P 1.3, tau 26): 90 min comfort period, one-hour override]\n");
    sim_opts o = base_opts();
    o.k = 1.0f / 50.0f;
    o.p = 1.3f;
    o.tau = 26.0f;
    o.program = PROGRAM_SHORT;
    o.program_n = sizeof(PROGRAM_SHORT) / sizeof(PROGRAM_SHORT[0]);
    o.comfort_c = 20.0f;
    o.ovr_day = 20;
    seed_stats st = run_seeds("90 min comfort", o, 50.0f);
    short_check("90 min comfort", st);
}

/* Wrong model kept (learning off, P twice the true one): the peak veto must not keep a cold
 * room off for long (design §6.2, safety net). */
static void test_wrong_model() {
    printf("[wrong model kept: P twice the true one, learning off]\n");
    static const char* lines[] = {"M Th=18.0 P=6.4 tau=35.0 L=3.0 Ld=1.0 Tev=nan hc=0.330",
                                  "W k=100 P=100 tau=100 L=100 Tev=0 hc=0"};
    sim_opts o = base_opts();
    o.no_learning = true;
    o.model_lines[0] = lines[0];
    o.model_lines[1] = lines[1];
    seed_stats st = run_seeds("P x2, no learning", o, 18.0f);
    CHECK(st.worst_cold_off <= 60, "wrong model: room below S - 0.3 with the heating off for %d min", st.worst_cold_off);
    CHECK(st.worst_unreached == 0, "wrong model: setpoint periods never reached %d", st.worst_unreached);
}

/* End of the preheat (design §6.2, §20): "continuous" hands over to the regulation without a
 * boiler pause at the start of the period, "early" stops as soon as the arrival is granted. */
static void test_preheat_end() {
    printf("[end of the preheat: early and continuous]\n");
    struct { float tau_h, p, tau; } const h[] = {{50.0f, 1.3f, 26.0f}, {30.0f, 2.0f, 25.0f}, {18.0f, 3.2f, 35.0f}};
    for (unsigned i = 0; i < 3; i++) {
        sim_opts o = base_opts();
        o.k = 1.0f / h[i].tau_h;
        o.p = h[i].p;
        o.tau = h[i].tau;
        char ne[40], nc[40];
        snprintf(ne, sizeof(ne), "1/k %.0f h, early", h[i].tau_h);
        snprintf(nc, sizeof(nc), "1/k %.0f h, continuous", h[i].tau_h);
        o.preheat_end = SMART_THERMAL_PREHEAT_END_EARLY;
        seed_stats e = run_seeds(ne, o, h[i].tau_h);
        o.preheat_end = SMART_THERMAL_PREHEAT_END_CONTINUOUS;
        seed_stats c = run_seeds(nc, o, h[i].tau_h);
        sweep_check(ne, e, h[i].tau);
        sweep_check(nc, c, h[i].tau);
        CHECK(2 * c.pauses <= e.pauses, "%s: pauses %d, early %d", nc, c.pauses, e.pauses);
        if (i == 0) CHECK(50 * c.pauses <= c.ups, "%s: pauses %d of %d", nc, c.pauses, c.ups);
        CHECK(c.on_h_day <= 1.02f * e.on_h_day, "%s: %.2f h/day on, early %.2f", nc, c.on_h_day, e.on_h_day);
    }
    // an unknown mode falls back to the default
    smart_thermal_room room;
    SMART_THERMAL_Config cfg;
    smart_thermal_default_config(&cfg);
    CHECK(cfg.preheat_end_mode == SMART_THERMAL_PREHEAT_END_CONTINUOUS, "default preheat end");
    cfg.preheat_end_mode = 9;
    room.begin(&cfg);
    room.get_config(&cfg);
    CHECK(cfg.preheat_end_mode == SMART_THERMAL_PREHEAT_END_CONTINUOUS, "unknown preheat end mode");
}

/* Position check of the room sensor (design §11.1). The room with a free hanging sensor is a
 * made-up one: light part 20 % of the capacity, exchange with the walls in 2.5 h, so the
 * reading falls fast to the walls' temperature and then slowly with them. */
static void test_sensor_check() {
    printf("[room sensor check: early / late night cooling]\n");
    static const char* prog[] = {"L Comfort 18.5", "L Low 15.0", "D Mon-Fri 06:30=Comfort 08:30=Low 17:30=Comfort 22:30=Low",
                                 "D Sat-Sun 08:00=Comfort 23:00=Low"};
    struct { const char* name; float k, p, tau, k_am, k_ma, k_me; unsigned expect; } const c[] = {
        {"room 50 h", 1.0f / 50.0f, 1.3f, 26.0f, 0.0f, 0.0f, 0.0f, SMART_THERMAL_SENSOR_OK},
        {"room 18 h", 1.0f / 18.0f, 3.2f, 35.0f, 0.0f, 0.0f, 0.0f, SMART_THERMAL_SENSOR_OK},
        {"sensor in the air", 0.015f, 5.0f, 10.0f, 0.4f, 0.1f, 0.012f, SMART_THERMAL_SENSOR_SUSPECT},
        {"room 5 h", 0.2f, 6.1f, 35.0f, 0.0f, 0.0f, 0.0f, SMART_THERMAL_SENSOR_SUSPECT}};
    for (unsigned i = 0; i < sizeof(c) / sizeof(c[0]); i++) {
        sim_opts o = base_opts();
        o.k = c[i].k;
        o.p = c[i].p;
        o.tau = c[i].tau;
        if (c[i].k_am > 0.0f) {
            o.two_node = true;
            o.k_am = c[i].k_am;
            o.k_ma = c[i].k_ma;
            o.k_me = c[i].k_me;
            o.program = prog;
            o.program_n = 4;
            o.comfort_c = 18.5f;
        }
        seed_stats st = run_seeds(c[i].name, o, 1.0f / c[i].k);
        printf("    ratio %.2f..%.2f, unknown %u ok %u suspect %u\n", st.ratio_min, st.ratio_max, st.sensor[0],
               st.sensor[1], st.sensor[2]);
        // never the wrong answer; a run may still lack the four useful nights
        CHECK(st.sensor[c[i].expect] + st.sensor[0] == SEEDS && st.sensor[0] <= 2U, "%s: sensor check, unknown %u ok %u suspect %u", c[i].name, st.sensor[0],
              st.sensor[1], st.sensor[2]);
        if (o.two_node) {
            CHECK(st.arr_max <= 0.6f && st.worst_win == 0, "%s: arrival max %.2f, false window %d min", c[i].name,
                  st.arr_max, st.worst_win);
        }
    }
    // no outdoor temperature: no answer
    metrics m;
    smart_thermal_room room;
    CHECK(room.get_sensor_check() == SMART_THERMAL_SENSOR_UNKNOWN && !smart_thermal_is_valid(room.get_sensor_ratio()),
          "sensor check unknown at start");
    run_house(NULL, 14, false, 6.0f, false, 7, &m, &room);
    CHECK(!smart_thermal_is_valid(room.get_sensor_ratio()), "sensor ratio without the outdoor temperature");
}

/* Speed of the open window detection (design §9.5, §21) */
static bool window_seen(const float* t, int n) {
    smart_thermal_room room;
    room.parse_line("L Comfort 20", NULL);
    room.parse_line("D All 06:00=Comfort", NULL);
    room.parse_line("M Th=30.0 P=2.0 tau=25.0 L=3.0 Ld=1.0 Tev=nan hc=0.330", NULL);
    room.parse_line("W k=80 P=60 tau=80 L=80 Tev=0 hc=0", NULL);
    clk c = {300000u, 1440 + 12 * 60};
    for (int i = 0; i < 30; i++) clk_step(room, &c, 20.0f);
    for (int i = 0; i < n; i++) {
        clk_step(room, &c, t[i]);
        if (room.is_window_open()) return true;
    }
    return false;
}

static void test_window_delay() {
    printf("[open window: detection delay and noise]\n");
    const float opened[] = {19.9375f, 19.6875f, 19.4375f};  // detected before the 8 min slope can
    const float glitch[] = {19.5f, 20.0f, 20.0f, 20.0f, 20.0f};
    const float jitter[] = {19.8125f, 20.0f, 19.75f, 20.0625f, 19.75f, 19.9375f, 19.6875f, 20.0f};
    const float slow[] = {20.0f, 19.9375f, 19.9375f, 19.9375f, 19.875f, 19.875f, 19.875f, 19.8125f, 19.8125f, 19.8125f};
    CHECK(window_seen(opened, 3), "window opened: seen within 3 min");
    CHECK(!window_seen(glitch, 5), "one wrong reading is not a window");
    CHECK(!window_seen(jitter, 8), "noise is not a window");
    CHECK(!window_seen(slow, 10), "slow cooling is not a window");

    struct { float tau_h, p, tau; } const h[] = {{50.0f, 1.3f, 26.0f}, {18.0f, 3.2f, 35.0f}, {10.0f, 3.2f, 35.0f}};
    const int at[] = {7 * 60 + 40, 13 * 60, 18 * 60 + 30};
    for (unsigned i = 0; i < 3; i++) {
        for (int strong = 1; strong >= 0; strong--) {
            int worst = 0, missed = 0, false_min = 0;
            float sum = 0.0f;
            for (unsigned j = 0; j < 9; j++) {
                sim_opts o = base_opts();
                o.k = 1.0f / h[i].tau_h;
                o.p = h[i].p;
                o.tau = h[i].tau;
                o.noise_c = 0.02f;
                o.seed = SEED_LIST[j / 3];
                o.win_day = 16;
                o.win_min = at[j % 3];
                o.win_k = strong ? 2.0f : 0.8f;
                metrics m;
                smart_thermal_room room;
                run_house(NULL, 21, true, 6.0f, false, 14, &m, &room, -1, -1, &o);
                if (m.win_delay < 0) missed++;
                if (m.win_delay > worst) worst = m.win_delay;
                sum += static_cast<float>(m.win_delay) / 9.0f;
                false_min += m.false_win_min;
            }
            printf("  1/k %2.0f h, window %.1f/h: delay mean %.1f worst %d min, missed %d, false %d min\n", h[i].tau_h,
                   strong ? 2.0f : 0.8f, sum, worst, missed, false_min);
            CHECK(missed == 0 && sum <= 3.0f && worst <= 5, "1/k %.0f h: window delay %.1f/%d min, missed %d",
                  h[i].tau_h, sum, worst, missed);
            CHECK(false_min == 0, "1/k %.0f h: false window %d min", h[i].tau_h, false_min);
        }
        // a noisy probe: no false window in 28 days
        sim_opts o = base_opts();
        o.k = 1.0f / h[i].tau_h;
        o.p = h[i].p;
        o.tau = h[i].tau;
        o.noise_c = 0.04f;
        metrics m;
        smart_thermal_room room;
        run_house(NULL, 28, true, 6.0f, false, 14, &m, &room, -1, -1, &o);
        CHECK(m.false_win_min == 0, "1/k %.0f h, noisy probe: false window %d min", h[i].tau_h, m.false_win_min);
    }
}

/* End of the open window (design §9.5, §22): earlier on a clear rebound, but in doubt off */
static int window_run(const float* t, int n, char* trace) {
    smart_thermal_room room;
    room.parse_line("L Comfort 20", NULL);
    room.parse_line("D All 06:00=Comfort", NULL);
    room.parse_line("M Th=30.0 P=2.0 tau=25.0 L=3.0 Ld=1.0 Tev=nan hc=0.330", NULL);
    room.parse_line("W k=80 P=60 tau=80 L=80 Tev=0 hc=0", NULL);
    clk c = {300000u, 1440 + 12 * 60};
    for (int i = 0; i < 30; i++) clk_step(room, &c, 20.0f);
    int first_end = -1;
    bool was = false;
    for (int i = 0; i < n; i++) {
        clk_step(room, &c, t[i]);
        bool w = room.is_window_open();
        if (was && !w && first_end < 0) first_end = i;
        was = w;
        trace[i] = w ? 'W' : '.';
    }
    trace[n] = '\0';
    return first_end;
}

static void test_window_end() {
    printf("[open window: end, lulls and trial period]\n");
    char tr[64];
    // made-up sequences: drop of 1 C in 4 min from 20 C, then ...
    const float rebound[] = {19.75f, 19.5f, 19.25f, 19.0f, 19.0f, 19.0f, 19.125f, 19.25f, 19.375f, 19.4375f, 19.5f, 19.5f, 19.5625f, 19.5625f};
    const float small[] = {19.75f, 19.5f, 19.25f, 19.0f, 18.9375f, 18.9375f, 18.9375f, 19.0f, 19.0625f, 19.0625f, 19.0625f, 19.0f, 18.9375f};
    const float lull[] = {19.75f, 19.5f, 19.25f, 19.0f, 19.0f, 19.0f, 19.125f, 19.25f, 19.375f, 19.375f, 19.25f, 19.125f, 19.0f, 18.9375f, 18.875f, 18.8125f};
    int e = window_run(rebound, 14, tr);
    printf("  rebound %s\n", tr);
    CHECK(e >= 5 && e <= 9 && strchr(tr + e, 'W') == NULL, "window closed: end at minute %d (%s)", e, tr);
    e = window_run(small, 13, tr);
    printf("  small   %s\n", tr);
    CHECK(e < 0, "a small rise is not a closed window (%s)", tr);
    e = window_run(lull, 16, tr);
    printf("  lull    %s\n", tr);
    CHECK(e > 0 && tr[12] == 'W' && tr[15] == 'W', "a lull: the window is reopened (%s)", tr);

    struct { const char* name; float share, exch; } const h[] = {
        {"room 18 h", 1.0f, 0.0f}, {"light 25 %, 20 min", 0.25f, 20.0f}, {"light 10 %, 10 min", 0.1f, 10.0f}};
    const int at[] = {7 * 60 + 40, 13 * 60, 18 * 60 + 30};
    int on = 0, open = 0;
    for (unsigned i = 0; i < 3; i++) {
        for (int gust = 0; gust < 2; gust++) {
            int n = 0, tail = 0, r_on = 0, r_open = 0;
            for (unsigned j = 0; j < 12; j++) {
                sim_opts o = base_opts();
                if (h[i].share < 1.0f) {
                    o.two_node = true;
                    o.k_am = 60.0f / h[i].exch;
                    o.k_ma = o.k_am * h[i].share / (1.0f - h[i].share);
                    o.k = 0.3f / 18.0f / h[i].share;
                    o.k_me = 0.7f / 18.0f / (1.0f - h[i].share);
                    o.p = 3.2f / h[i].share;
                }
                o.noise_c = 0.015f;
                o.seed = SEED_LIST[j / 3];
                o.win_day = 16;
                o.win_min = at[j % 3];
                o.win_k = 1.5f;
                o.win_len = 25;
                o.win_gust = (gust != 0);
                metrics m;
                smart_thermal_room room;
                run_house(NULL, 17, true, 6.0f, false, 14, &m, &room, -1, -1, &o);
                if (m.win_delay < 0) continue;
                n++;
                tail += m.win_tail;
                r_on += m.win_open_on;
                r_open += m.win_open_min;
            }
            printf("  %-18s %s: seen %d/12, heating on %d of %d min open, end %.1f min after the closing\n", h[i].name,
                   gust ? "gusts " : "steady", n, r_on, r_open, static_cast<float>(tail) / static_cast<float>(n));
            if (gust) {
                on += r_on;
                open += r_open;
            } else {
                CHECK(r_on == 0, "%s: heating on with the window open, %d min", h[i].name, r_on);
            }
            CHECK(tail <= 10 * n, "%s: still off %d min after %d closings", h[i].name, tail, n);
        }
    }
    CHECK(20 * on <= 3 * open, "gusts: heating on %d of %d min with the window open", on, open);
}

/* Radiator pulse with the return regime still unknown (design §9.6, §23): starts from pipes
 * that are not cold, a late boiler, hot water priority. Simple made-up circuit: flow toward
 * 60 C while the boiler heats, return following it in about 7 min, radiators in 25 min. */
struct pipes {
    float boiler, flow, ret, charge;
    int on_min;
};

static void pipes_step(pipes* p, bool on, int delay_min, bool hot_water) {
    if (on) {
        p->on_min++;
    } else {
        p->on_min = 0;
    }
    for (int s = 0; s < 6; s++) {
        if (on) {
            float target = (p->on_min > delay_min && !hot_water) ? 60.0f : p->ret;
            p->boiler += (target - p->boiler) * 0.12f;
            p->flow += (p->boiler - p->flow) * 0.12f;
            p->ret += (19.0f + 0.78f * (p->flow - 19.0f) - p->ret) / 42.0f;
            float u = smart_thermal_clampf((0.5f * (p->flow + p->ret) - 19.0f) / 36.0f, 0.0f, 1.0f);
            p->charge += (u - p->charge) / 150.0f;
        } else {
            p->charge -= p->charge / 150.0f;
            p->flow += (22.0f - p->flow) * 0.004f;
            p->ret += (22.0f - p->ret) * 0.004f;
        }
    }
}

static void test_pulse_starts() {
    printf("[radiator pulse, return regime unknown: different starts]\n");
    struct start_case {
        const char* name;
        int before_on, before_off;  // heating before the request, then pause (minutes)
        int running;                // the heating is already on since these minutes
        int delay;                  // boiler delay
        int dhw_from, dhw_to;       // hot water priority, minutes of the pulse
        float flow, ret;            // pipes at the request, 0 = as simulated
        int lo, hi;                 // accepted duration
    };
    const start_case cs[] = {
        {"lukewarm pipes", 3, 5, 0, 3, 0, 0, 43.9f, 27.6f, 10, 22},
        {"lukewarm, boiler late", 3, 5, 0, 8, 0, 0, 40.0f, 24.0f, 14, 28},
        {"cold", 0, 0, 0, 3, 0, 0, 0.0f, 0.0f, 11, 23},
        {"cold, boiler 12 min late", 0, 0, 0, 12, 0, 0, 0.0f, 0.0f, 20, 29},
        {"3 min into an ON", 0, 0, 3, 3, 0, 0, 0.0f, 0.0f, 8, 23},
        {"12 min into an ON", 0, 0, 12, 3, 0, 0, 0.0f, 0.0f, 1, 14},
        {"circuit still hot", 40, 4, 0, 2, 0, 0, 0.0f, 0.0f, 0, 4},
        {"hot water at 9-17 min", 0, 0, 0, 3, 9, 17, 0.0f, 0.0f, 18, 29}};
    for (unsigned i = 0; i < sizeof(cs) / sizeof(cs[0]); i++) {
        const start_case& x = cs[i];
        smart_thermal_room room;
        room.parse_line("L Low 10", NULL);
        room.parse_line("D All 00:00=Low", NULL);
        room.parse_line("M Th=60 P=1.3 tau=25 L=4 Ld=1 Tev=nan hc=0.330", NULL);
        room.parse_line("W k=80 P=60 tau=80 L=80 Tev=0 hc=0", NULL);
        pipes p = {20.0f, 20.0f, 20.0f, 0.0f, 0};
        const int request = 60 + x.before_on + x.before_off + x.running;
        uint8_t out = 0;
        int end = -1;
        for (int m = 0; m < request + 40 && end < 0; m++) {
            bool on = (m >= request) ? out != 0U
                                     : (m >= 60 && m < 60 + x.before_on) || m >= request - x.running;
            if (m == request) {
                if (x.flow > 0.0f) {
                    p.flow = x.flow;
                    p.ret = x.ret;
                    p.boiler = x.ret - 1.0f;
                }
                room.heat_radiators();
            }
            pipes_step(&p, on, x.delay, m - request >= x.dhw_from && m - request < x.dhw_to);
            SMART_THERMAL_Time tm = smart_thermal_make_time(900000u + static_cast<uint32_t>(m) * 60u, 2,
                                                            (10 + m / 60) % 24, m % 60);
            SMART_THERMAL_Inputs in = smart_thermal_make_inputs(tm, 19.0f, 5.0f);
            in.heat_actual = on ? 1 : 0;
            in.t_flow = p.flow;
            in.t_return = p.ret;
            out = room.update(in);
            if (m > request && !room.is_heating_radiators()) end = m - request;
        }
        printf("  %-26s %2d min, flow %.0f return %.0f, radiators %.2f, h_cut %.3f\n", x.name, end, p.flow, p.ret,
               p.charge, room.get_radiator_warm_charge());
        CHECK(end >= x.lo && end <= x.hi, "%s: pulse %d min (%d..%d)", x.name, end, x.lo, x.hi);
        CHECK(p.charge >= 0.25f, "%s: radiators still cold, %.2f", x.name, p.charge);
        CHECK(room.get_radiator_warm_charge() >= 0.25f, "%s: h_cut %.3f", x.name, room.get_radiator_warm_charge());
    }
}

/* Steady state of the water (design §5.1, §24): boiler set differently, wrong initial estimate,
 * long hot water priority */
static void regime_minutes(smart_thermal_room& room, clk* c, int minutes, float flow, float ret) {
    for (int i = 0; i < minutes; i++) {
        c->mono += 60u;
        c->mow = (c->mow + 1) % (7 * 1440);
        SMART_THERMAL_Time tm;
        tm.mono_s = c->mono;
        tm.dow = static_cast<uint8_t>(c->mow / 1440);
        tm.minute_of_day = static_cast<uint16_t>(c->mow % 1440);
        tm.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
        SMART_THERMAL_Inputs in = smart_thermal_make_inputs(tm, 20.0f, 5.0f);
        in.heat_actual = 1;
        in.t_flow = flow;
        in.t_return = ret;
        room.update(in);
    }
}

static void test_water_regime() {
    printf("[steady state of the water]\n");
    smart_thermal_room room;
    SMART_THERMAL_Config cfg;
    smart_thermal_default_config(&cfg);
    cfg.t_flow_c = 70.0f;
    room.begin(&cfg);
    room.parse_line("M Th=60 P=1.10 tau=20 L=4 Ld=1 Tev=nan hc=0.330", NULL);
    room.parse_line("W k=80 P=60 tau=80 L=80 Tev=0 hc=0", NULL);
    clk c = {100000u, 1440};
    regime_minutes(room, &c, 50, 60.0f, 52.0f);
    CHECK(fabsf(room.get_flow_regime_c() - 60.0f) < 0.1f && fabsf(room.get_return_regime_c() - 52.0f) < 0.1f,
          "wrong estimate replaced: %.1f/%.1f", room.get_flow_regime_c(), room.get_return_regime_c());
    regime_minutes(room, &c, 120, 45.0f, 43.5f);
    CHECK(fabsf(room.get_flow_regime_c() - 60.0f) < 0.1f, "2 h of hot water are not a steady state: %.1f",
          room.get_flow_regime_c());
    float p0 = room.get_heating_power();
    // enough for the 5 min means to settle, less than the 15 min of a new setting
    regime_minutes(room, &c, 30, 53.0f, 46.4f);
    float before = room.get_flow_regime_c();
    regime_minutes(room, &c, 20, 53.0f, 46.4f);
    float expect = powf((53.0f - 20.0f) / (60.0f - 20.0f), 1.3f);
    printf("  60/52 -> 53/46.4: flow %.1f then %.1f, P %.2f -> %.2f (expected x%.2f)\n", before, room.get_flow_regime_c(),
           p0, room.get_heating_power(), expect);
    CHECK(fabsf(before - 60.0f) < 0.1f, "new setting only after 15 steady minutes: %.1f", before);
    CHECK(fabsf(room.get_flow_regime_c() - 53.0f) < 0.1f && fabsf(room.get_return_regime_c() - 46.4f) < 0.1f,
          "new setting learned: %.1f/%.1f", room.get_flow_regime_c(), room.get_return_regime_c());
    CHECK(fabsf(room.get_heating_power() / p0 - expect) < 0.08f, "P scaled once: %.2f -> %.2f, expected x%.2f", p0,
          room.get_heating_power(), expect);

    struct { const char* name; float cfg_c, flow, flow2; bool dhw; float expect; } const cs[] = {
        {"estimate 70, real 60", 70.0f, 60.0f, 0.0f, false, 60.0f},
        {"boiler 70 -> 60 on day 12", 70.0f, 70.0f, 60.0f, false, 60.0f},
        {"boiler 60 -> 70 on day 12", 60.0f, 60.0f, 70.0f, false, 70.0f},
        {"hot water also mid-ON", 60.0f, 60.0f, 0.0f, true, 60.0f}};
    for (unsigned i = 0; i < 4; i++) {
        float flow = 0.0f, arr = 0.0f, worst = 0.0f, p = 0.0f;
        int n = 0;
        for (unsigned j = 0; j < 4; j++) {
            sim_opts o = base_opts();
            o.seed = SEED_LIST[j];
            o.probes = true;
            o.dhw_mid = cs[i].dhw;
            o.flow_cfg_c = cs[i].cfg_c;
            o.flow_c = cs[i].flow;
            o.flow2_c = cs[i].flow2;
            o.flow2_day = 12;
            metrics m;
            smart_thermal_room r;
            run_house(NULL, 24, true, 6.0f, false, 14, &m, &r, -1, -1, &o);
            flow += 0.25f * r.get_flow_regime_c();
            p += 0.25f * r.get_heating_power();
            arr += m.arr_err_signed;
            n += m.arr_n;
            if (m.arr_err_max > worst) worst = m.arr_err_max;
            CHECK(fabsf(r.get_flow_regime_c() - cs[i].expect) < 1.0f, "%s: flow regime %.1f", cs[i].name,
                  r.get_flow_regime_c());
        }
        arr /= static_cast<float>(n);
        printf("  %-26s flow %.1f P %.2f, arrival from day 14 %+.2f worst %.2f\n", cs[i].name, flow, p, arr, worst);
        CHECK(arr > -0.25f && arr < 0.35f && worst <= 1.0f, "%s: arrival %+.2f worst %.2f", cs[i].name, arr, worst);
    }
}

/* A manual setpoint that ends at a lower period (design §6.2, §24): with a slow room and a
 * noisy probe the long prediction must not switch the heating on and off */
static void test_manual_cycles() {
    printf("[manual setpoint before a lower period, slow house, noisy probe]\n");
    for (uint8_t mode = 0; mode < 2U; mode++) {
        sim_opts o = base_opts();
        o.k = 1.0f / 50.0f;
        o.p = 1.3f;
        o.tau = 15.0f;
        o.noise_c = 0.02f;
        o.daily_ovr = true;
        o.preheat_end = mode;
        seed_stats st = run_seeds(mode ? "early" : "continuous", o, 50.0f);
        CHECK(st.short_day <= 0.2f && st.worst_short_day <= 0.5f, "manual cycles: short %.2f/day (worst %.2f)",
              st.short_day, st.worst_short_day);
        CHECK(st.worst_unreached == 0, "manual setpoint never reached %d", st.worst_unreached);
    }
}

/* Preheat right after a window (design §9.5, §24): the room is still going back up */
static void test_window_preheat() {
    printf("[preheat after an open window]\n");
    smart_thermal_room room;
    room.parse_line("L Comfort 21", NULL);
    room.parse_line("L Low 18", NULL);
    room.parse_line("D All 08:00=Low 13:15=Comfort 22:00=Low", NULL);
    room.parse_line("M Th=60.0 P=1.0 tau=15.0 L=4.0 Ld=1.0 Tev=nan hc=0.330", NULL);
    room.parse_line("W k=80 P=60 tau=80 L=80 Tev=0 hc=0", NULL);
    clk c = {300000u, 1440 + 11 * 60};
    for (int i = 0; i < 40; i++) clk_step(room, &c, 20.0f);
    CHECK(room.get_output() == 0U, "no preheat yet before the window");
    const float t[] = {19.75f, 19.5f, 19.25f, 19.0f, 19.0f, 19.0f, 19.125f, 19.25f, 19.375f, 19.4375f, 19.5f, 19.5625f, 19.625f,
                       19.6875f, 19.75f, 19.75f, 19.8125f, 19.8125f, 19.8125f, 19.8125f, 19.8125f, 19.8125f, 19.8125f, 19.8125f};
    char tr[32];
    int closed = -1, on = -1;
    for (int i = 0; i < 24; i++) {
        uint8_t out = clk_step(room, &c, t[i]);
        bool w = room.is_window_open();
        if (closed < 0 && i > 3 && !w) closed = i;
        if (closed >= 0 && on < 0 && out != 0U) on = i;
        tr[i] = w ? 'W' : (out != 0U) ? '1' : '.';
    }
    tr[24] = '\0';
    printf("  %s (W window, 1 heating)\n", tr);
    CHECK(closed > 0 && closed < 12 && (on < 0 || on >= 17), "heating at minute %d while the room goes back up", on);
}

int main() {
    test_schedule();
    test_overrides();
    test_return_temp();
    test_levels();
    test_nopre();
    test_pulse();
    test_pulse_starts();
    test_house();
    test_v02_scenarios();
    test_sweeps();
    test_program_step();
    test_return_physics();
    test_room_input();
    test_heat_blocked();
    test_short_period();
    test_wrong_model();
    test_preheat_end();
    test_sensor_check();
    test_window_delay();
    test_window_end();
    test_water_regime();
    test_manual_cycles();
    test_window_preheat();
    printf("\n%d checks, %d failed\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
