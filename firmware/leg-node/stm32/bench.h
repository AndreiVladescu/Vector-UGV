#ifndef BENCH_H
#define BENCH_H

/* -DSIM_SERVOS=ON, Nucleo only: three simulated servos and the side board's analog readings
   behind the real leg logic, so the leg runs on the chip and the bus with nothing wired.
   The PWM pins stay idle. test/hil.py sets the faults over SWD. */

#include <stdbool.h>
#include <stdint.h>

struct bench {
    uint16_t load_ma;      /* leg current while the buck is on */
    uint16_t ntc_mv;
    uint8_t pg_fail;       /* power-good low */
    uint8_t estop;         /* e-stop line low */
    uint8_t dead;          /* bit per joint: the servo doesn't move */
    uint8_t open;          /* bit per joint: wiper wire broken */
    uint32_t hang;         /* 1: stop the main loop, for the watchdog */
    uint32_t tick_max_us;  /* longest 1 ms tick so far; write 0 to start again */
};
extern volatile struct bench bench;

void bench_init(void);
void bench_step(void); /* every millisecond, before the leg logic */
void bench_pwm(int joint, int us);
void bench_buck(bool on);
void bench_adc(int ch, uint16_t *out, int n);

#endif
