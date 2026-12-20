/*
 * SmartThermal benchmark scenario, shared by the Arduino sketch, the ESP-IDF example and
 * the PC reference (test/native/bench_main.cpp).
 *
 * KEEP THE COPIES IDENTICAL: examples/Benchmark/bench_sim.h and
 * examples/benchmark_idf/main/bench_sim.h (the PC build checks it).
 *
 * A simulated house the library does not know (1/k = 18 h, P = 3.2 °C/h, tau = 35 min,
 * boiler delay 3 min or 9 min with domestic hot water, cooking on workday evenings, an
 * open window on day 9) runs at full speed for BENCH_DAYS days, then BENCH_STRESS_DAYS
 * more with a 24 h preheat horizon (worst case for the CPU time of update()).
 *
 * Output (115200 baud): data rows as CSV, everything else as comment lines starting
 * with '#'. The column names are declared by a "#cols:" line.
 *   - one CSV row per simulated hour;
 *   - at the end "#done" followed by the learned model ("#M ...", "#W ...", "#Q ...").
 *
 * Include the SmartThermal core header (smart_thermal_room.h) before this file.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#ifndef SMART_THERMAL_BENCH_SIM_H
#define SMART_THERMAL_BENCH_SIM_H

#include <math.h>
#include <stdint.h>
#include <string.h>

/* 28 + 2 days: about 30 minutes on a Mega. A quick run (about 12 minutes, the open window
 * of day 9 included): -DBENCH_DAYS=10 -DBENCH_STRESS_DAYS=1. */
#ifndef BENCH_DAYS
#define BENCH_DAYS 28
#endif
#ifndef BENCH_STRESS_DAYS
#define BENCH_STRESS_DAYS 2
#endif

typedef uint32_t (*bench_us_fn)(void);    /* microsecond clock */
typedef int32_t (*bench_free_fn)(void);   /* lowest free memory seen (bytes), -1 = unknown */
typedef void (*bench_write_fn)(const char* line);

typedef struct {
    smart_thermal_room* room;
    bench_write_fn      write;
    /* house */
    float    k, p, tau, t, h, delay_min, on_min;
    int      cmd;
    uint32_t rng;
    /* run */
    uint32_t minute;      /* simulated minutes since Monday 00:00 */
    uint8_t  out;
    bool     finished;
    /* hourly statistics */
    uint32_t us_sum, us_max;
    uint16_t on_count, n;
    float    arr_err;     /* NAN when no comfort period started in this hour */
} bench_ctx;

/* ---- small helpers (no printf("%f"): not available on AVR) ---- */

static void bench_put(char* buf, size_t size, size_t* len, const char* s) {
    while (*s != '\0' && *len + 1U < size) buf[(*len)++] = *s++;
    buf[*len] = '\0';
}

static void bench_put_i(char* buf, size_t size, size_t* len, int32_t v) {
    char tmp[12];
    uint8_t n = 0;
    bool neg = v < 0;
    uint32_t u = neg ? static_cast<uint32_t>(-v) : static_cast<uint32_t>(v);
    do {
        tmp[n++] = static_cast<char>('0' + (u % 10UL));
        u /= 10UL;
    } while (u > 0UL && n < 11U);
    if (neg) tmp[n++] = '-';
    char out[13];
    uint8_t k = 0;
    while (n > 0U) out[k++] = tmp[--n];
    out[k] = '\0';
    bench_put(buf, size, len, out);
}

static void bench_put_f(char* buf, size_t size, size_t* len, float v, uint8_t dec) {
    if (isnan(v) || isinf(v)) return;  /* empty CSV field */
    int32_t scale = 1;
    for (uint8_t i = 0; i < dec; i++) scale *= 10;
    bool neg = v < 0.0f;
    float a = neg ? -v : v;
    int32_t x = static_cast<int32_t>(a * static_cast<float>(scale) + 0.5f);
    if (neg && x > 0) bench_put(buf, size, len, "-");
    bench_put_i(buf, size, len, x / scale);
    if (dec > 0U) {
        bench_put(buf, size, len, ".");
        int32_t f = x % scale;
        for (int32_t d = scale / 10; d > 0; d /= 10) {
            char c[2] = {static_cast<char>('0' + (f / d) % 10), '\0'};
            bench_put(buf, size, len, c);
        }
    }
}

static float bench_rand(bench_ctx* b) {
    b->rng = b->rng * 1103515245UL + 12345UL;
    return static_cast<float>((b->rng >> 8) & 0xFFFFUL) / 65535.0f;
}

static float bench_outdoor(uint32_t minute) {
    float day_f = static_cast<float>(minute) / 1440.0f;
    float hour = static_cast<float>(minute % 1440UL) / 60.0f;
    return 6.0f - 0.15f * day_f + 4.0f * sinf(2.0f * 3.14159265f * (hour - 12.0f) / 24.0f);
}

static float bench_gain(uint32_t minute) {
    uint32_t day = minute / 1440UL;
    uint32_t mod = minute % 1440UL;
    bool workday = (day % 7UL) < 5UL;
    if (workday && mod >= 19UL * 60UL && mod < 20UL * 60UL + 30UL) return 1.2f;   /* cooking */
    if (!workday && (day % 2UL) == 0UL && mod >= 12UL * 60UL && mod < 14UL * 60UL) return 1.0f;
    return 0.0f;
}

static void bench_house_step(bench_ctx* b, float te, float q, float window_k, float dt_min) {
    if (b->out != 0U && b->cmd == 0) {
        b->on_min = 0.0f;
        b->delay_min = 3.0f + ((bench_rand(b) < 0.2f) ? 6.0f : 0.0f);  /* DHW priority */
    }
    b->cmd = (b->out != 0U) ? 1 : 0;
    if (b->cmd != 0) b->on_min += dt_min;
    float u = (b->cmd != 0 && b->on_min >= b->delay_min) ? 1.0f : 0.0f;
    float a = expf(-dt_min / b->tau);
    float h1 = u + (b->h - u) * a;
    float hav = 0.5f * (b->h + h1);
    float phi = powf((60.0f - b->t) / 40.0f, 1.3f);
    b->t += dt_min / 60.0f * (-(b->k + window_k) * (b->t - te) + b->p * hav * phi + q);
    b->h = h1;
}

static const char* const BENCH_PROGRAM[] = {
    "L Comfort 21.0",
    "L Eco 17.0",
    "L Night 18.0",
    "D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Night",
    "D Sat-Sun 08:00=Comfort 23:00=Night",
};

static const char* const BENCH_COLS =
    "#cols:phase,day,hour,T,Te,SP,on_min,state,mode,us_avg,us_max,free_min,Th,P,tau,L,conf,arr_err";

static bench_write_fn g_bench_model_write = NULL;
static void bench_model_line(const char* line) {
    char buf[200];
    size_t len = 0;
    buf[0] = '\0';
    bench_put(buf, sizeof(buf), &len, "#");
    bench_put(buf, sizeof(buf), &len, line);
    if (g_bench_model_write != NULL) g_bench_model_write(buf);
}

/** Prepare the room and print the header. */
static void bench_begin(bench_ctx* b, smart_thermal_room* room, bench_write_fn write) {
    memset(b, 0, sizeof(*b));
    b->room = room;
    b->write = write;
    b->k = 1.0f / 18.0f;
    b->p = 3.2f;
    b->tau = 35.0f;
    b->t = 18.0f;
    b->delay_min = 3.0f;
    b->rng = 12345UL;
    b->arr_err = NAN;

    SMART_THERMAL_Config cfg;
    smart_thermal_default_config(&cfg);
    cfg.t_flow_c = 60.0f;
    room->begin(&cfg);
    for (uint8_t i = 0; i < sizeof(BENCH_PROGRAM) / sizeof(BENCH_PROGRAM[0]); i++) {
        room->parse_line(BENCH_PROGRAM[i], NULL);
    }
    write("#SmartThermal benchmark v1");
    char buf[80];
    size_t len = 0;
    buf[0] = '\0';
    bench_put(buf, sizeof(buf), &len, "#days ");
    bench_put_i(buf, sizeof(buf), &len, BENCH_DAYS);
    bench_put(buf, sizeof(buf), &len, " + stress ");
    bench_put_i(buf, sizeof(buf), &len, BENCH_STRESS_DAYS);
    bench_put(buf, sizeof(buf), &len, " (24 h preheat horizon)");
    write(buf);
    write(BENCH_COLS);
}

/**
 * One simulated minute. @return false when the run is over (the model has been printed).
 */
static bool bench_step(bench_ctx* b, bench_us_fn us, bench_free_fn free_mem) {
    if (b->finished) return false;
    const uint32_t total = static_cast<uint32_t>(BENCH_DAYS + BENCH_STRESS_DAYS) * 1440UL;
    uint32_t m = b->minute;
    uint32_t day = m / 1440UL;
    uint32_t mod = m % 1440UL;
    uint8_t dow = static_cast<uint8_t>(day % 7UL);
    float te = bench_outdoor(m);
    float q = bench_gain(m);
    float window_k = (day == 9UL && mod >= 7UL * 60UL + 40UL && mod < 7UL * 60UL + 55UL) ? 2.5f : 0.0f;

    if (m == static_cast<uint32_t>(BENCH_DAYS) * 1440UL) {
        SMART_THERMAL_Config cfg;
        b->room->get_config(&cfg);
        cfg.max_preheat_min = 0;  /* 24 h horizon: worst case */
        b->room->set_config(cfg);
    }

    for (uint8_t s = 0; s < 6U; s++) bench_house_step(b, te, q, window_k, 1.0f / 6.0f);
    float meas = floorf(b->t / 0.0625f + 0.5f) * 0.0625f;  /* DS18B20 resolution */

    SMART_THERMAL_Time tm;
    tm.mono_s = 1700000000UL + m * 60UL;
    tm.dow = dow;
    tm.minute_of_day = static_cast<uint16_t>(mod);
    tm.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
    SMART_THERMAL_Inputs in = smart_thermal_make_inputs(tm, meas, te);

    uint32_t t0 = us();
    b->out = b->room->update(in);
    uint32_t dt = us() - t0;

    b->us_sum += dt;
    if (dt > b->us_max) b->us_max = dt;
    if (b->out != 0U) b->on_count++;
    b->n++;
    bool start = (dow < 5U && (mod == 6UL * 60UL + 30UL || mod == 17UL * 60UL + 30UL)) ||
                 (dow >= 5U && mod == 8UL * 60UL);
    if (start && b->room->get_setpoint() > 20.9f) b->arr_err = b->t - 20.5f;

    if (mod % 60UL == 59UL) {
        char buf[200];
        size_t len = 0;
        buf[0] = '\0';
        bench_put_i(buf, sizeof(buf), &len, (day >= static_cast<uint32_t>(BENCH_DAYS)) ? 1 : 0);
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_i(buf, sizeof(buf), &len, static_cast<int32_t>(day));
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_i(buf, sizeof(buf), &len, static_cast<int32_t>(mod / 60UL));
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_f(buf, sizeof(buf), &len, b->t, 3);
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_f(buf, sizeof(buf), &len, te, 2);
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_f(buf, sizeof(buf), &len, b->room->get_setpoint(), 1);
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_i(buf, sizeof(buf), &len, b->on_count);
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_i(buf, sizeof(buf), &len, b->room->get_state());
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_i(buf, sizeof(buf), &len, b->room->get_mode());
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_i(buf, sizeof(buf), &len, static_cast<int32_t>(b->us_sum / (b->n > 0U ? b->n : 1U)));
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_i(buf, sizeof(buf), &len, static_cast<int32_t>(b->us_max));
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_i(buf, sizeof(buf), &len, free_mem());
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_f(buf, sizeof(buf), &len, b->room->get_house_time_constant_h(), 2);
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_f(buf, sizeof(buf), &len, b->room->get_heating_power(), 3);
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_f(buf, sizeof(buf), &len, b->room->get_radiator_time_constant_min(), 2);
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_f(buf, sizeof(buf), &len, b->room->get_boiler_delay_min(), 2);
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_i(buf, sizeof(buf), &len, b->room->get_model_confidence());
        bench_put(buf, sizeof(buf), &len, ",");
        bench_put_f(buf, sizeof(buf), &len, b->arr_err, 3);
        b->write(buf);
        b->us_sum = 0;
        b->us_max = 0;
        b->on_count = 0;
        b->n = 0;
        b->arr_err = NAN;
    }

    b->minute++;
    if (b->minute >= total) {
        b->write("#done");
        g_bench_model_write = b->write;
        b->room->print_model(bench_model_line);
        b->finished = true;
        return false;
    }
    return true;
}

#endif /* SMART_THERMAL_BENCH_SIM_H */
