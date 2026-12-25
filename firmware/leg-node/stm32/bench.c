#include "bench.h"

#include "board.h"
#include "hal.h"
#include "servo_sim.h"

volatile struct bench bench = {.load_ma = 500, .ntc_mv = 1650};

static struct servo_sim servo[3];
static uint16_t wiper[3];
static bool on;
static uint32_t rng = 12345;

void bench_init(void)
{
    /* not the defaults, so a calibration has something to find */
    servo_sim_init(&servo[0], 1580.0f, 1.420f, 1400.0f);
    servo_sim_init(&servo[1], 1540.0f, 1.450f, 1500.0f);
    servo_sim_init(&servo[2], 1610.0f, 1.390f, 1650.0f);
    for (int j = 0; j < 3; j++)
        servo[j].spike_mv = 0; /* the noise is added below, in integers: 48 samples a tick */
}

void bench_step(void)
{
    for (int j = 0; j < 3; j++) {
        servo[j].dead = bench.dead >> j & 1;
        servo_sim_step(&servo[j], 0.001f);
        wiper[j] = bench.open >> j & 1 ? 0 : servo_sim_wiper_mv(&servo[j]);
    }
}

void bench_pwm(int joint, int us) { servo_sim_pulse(&servo[joint], us); }

void bench_buck(bool enable)
{
    on = enable;
    for (int j = 0; j < 3; j++)
        servo_sim_power(&servo[j], on);
}

void bench_adc(int ch, uint16_t *out, int n)
{
    int v = 0;
    switch (ch) {
    case ADC_POT0: case ADC_POT1: case ADC_POT2: v = wiper[ch - ADC_POT0]; break;
    case ADC_I_LEG: v = 12 + (on ? bench.load_ma / 5 : 0); break; /* 20 V/V over 10 mohm, 12 mV offset */
    case ADC_NTC: v = bench.ntc_mv; break;
    case ADC_VBAT: v = 2000; break;       /* 15.3 V */
    case ADC_6V0: v = on ? 2400 : 0; break;
    }
    for (int i = 0; i < n; i++) {
        int s = v;
        if (ch <= ADC_POT2 && v) {
            rng = rng * 1664525u + 1013904223u;
            s += (int)(rng >> 24) % 21 - 10;
            if ((rng >> 12 & 15) == 0)
                s += rng >> 11 & 1 ? 300 : -300;
        }
        out[i] = (uint16_t)(s < 0 ? 0 : s > 3300 ? 3300 : s);
    }
}
