// Hardware PWM support on samd21, samc21, samd51, and same5x
//
// Copyright (C) 2018-2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "command.h" // shutdown
#include "gpio.h" // gpio_pwm_write
#include "internal.h" // GPIO
#include "sched.h" // sched_shutdown

// Available TCC devices
struct tcc_info_s {
    Tcc *tcc;
    uint32_t pclk_id, pm_id;
};
static const struct tcc_info_s tcc_info[] = {
    { TCC0, TCC0_GCLK_ID, ID_TCC0 },
    { TCC1, TCC1_GCLK_ID, ID_TCC1 },
    { TCC2, TCC2_GCLK_ID, ID_TCC2 },
#ifdef TCC3
    { TCC3, TCC3_GCLK_ID, ID_TCC3 },
#endif
};

// PWM pins and their TCC device/channel
struct gpio_pwm_info {
    uint8_t gpio, ptype, tcc, channel;
};
static const struct gpio_pwm_info pwm_regs[] = {
#if CONFIG_MACH_SAMX5
    { GPIO('B', 11), 'G', 1, 1 },
    { GPIO('B', 16), 'G', 0, 4 },
#ifdef TCC3
    { GPIO('B', 17), 'F', 3, 1 },
#endif
#else
    { GPIO('A', 4),  'E', 0, 0 },
    { GPIO('A', 5),  'E', 0, 1 },
    { GPIO('A', 6),  'E', 1, 0 },
    { GPIO('A', 7),  'E', 1, 1 },
    { GPIO('A', 8),  'E', 0, 0 },
    { GPIO('A', 9),  'E', 0, 1 },
    { GPIO('A', 10), 'E', 1, 0 },
    { GPIO('A', 11), 'E', 1, 1 },
    { GPIO('A', 12), 'E', 2, 0 },
    { GPIO('A', 13), 'E', 2, 1 },
    { GPIO('A', 16), 'E', 2, 0 },
    { GPIO('A', 17), 'E', 2, 1 },
    { GPIO('A', 18), 'F', 0, 2 },
    { GPIO('A', 19), 'F', 0, 3 },
    { GPIO('A', 24), 'F', 1, 2 },
    { GPIO('A', 25), 'F', 1, 3 },
    { GPIO('A', 30), 'E', 1, 0 },
    { GPIO('A', 31), 'E', 1, 1 },
    { GPIO('B', 30), 'E', 0, 0 },
    { GPIO('B', 31), 'E', 0, 1 },
#endif
};

#define MAX_PWM (1<<15)
DECL_CONSTANT("PWM_MAX", MAX_PWM);

struct gpio_pwm
gpio_pwm_setup(uint8_t pin, uint32_t cycle_time, uint32_t val)
{
    // Find pin in pwm_regs table
    const struct gpio_pwm_info *p = pwm_regs;
    for (; ; p++) {
        if (p >= &pwm_regs[ARRAY_SIZE(pwm_regs)])
            shutdown("Not a valid PWM pin");
        if (p->gpio == pin)
            break;
    }

    // Enable timer clock
    enable_pclock(tcc_info[p->tcc].pclk_id, tcc_info[p->tcc].pm_id);

    // Convert cycle_time from CONFIG_CLOCK_FREQ to timer clock ticks
    uint32_t pclk = get_pclock_frequency(tcc_info[p->tcc].pclk_id);
    if (pclk != CONFIG_CLOCK_FREQ) {
        uint32_t mult = pclk / 2000000, div = CONFIG_CLOCK_FREQ / 2000000;
        uint32_t max_cycle_time = UINT32_MAX / mult - div;
        if (cycle_time > max_cycle_time)
            cycle_time = max_cycle_time;
        cycle_time = DIV_ROUND_CLOSEST(cycle_time * mult, div);
    }

    // Map cycle_time to pwm clock divisor
    uint32_t cs = 0, period_ticks = cycle_time;
    uint32_t prescaler_div[] = { 1, 2, 4, 8, 16, 64, 256, 1024 };
    while (period_ticks > MAX_PWM && cs < ARRAY_SIZE(prescaler_div) - 1) {
        cs++;
        period_ticks = DIV_ROUND_CLOSEST(cycle_time, prescaler_div[cs]);
    }
    if (period_ticks > MAX_PWM)
        period_ticks = MAX_PWM;
    if (period_ticks < 2)
        period_ticks = 2;
    uint32_t ctrla = TCC_CTRLA_ENABLE | TCC_CTRLA_PRESCALER(cs);

    // Enable timer
    Tcc *tcc = tcc_info[p->tcc].tcc;
    uint32_t old_ctrla = tcc->CTRLA.reg;
    if (old_ctrla & TCC_CTRLA_ENABLE) {
        // Timer is shared between channels - prescaler and period must match
        while (tcc->SYNCBUSY.reg & TCC_SYNCBUSY_PER)
            ;
        if (old_ctrla != ctrla || tcc->PER.reg != period_ticks - 1)
            shutdown("PWM already programmed at different speed");
    } else {
        tcc->CTRLA.reg = ctrla & ~TCC_CTRLA_ENABLE;
        tcc->WAVE.reg = TCC_WAVE_WAVEGEN_NPWM;
        tcc->PER.reg = period_ticks - 1;
        tcc->CTRLA.reg = ctrla;
    }

    // Set initial value
    struct gpio_pwm g = (struct gpio_pwm) {
#if CONFIG_MACH_SAMD21
        .reg = (void*)&tcc->CCB[p->channel].reg,
#else
        .reg = (void*)&tcc->CCBUF[p->channel].reg,
#endif
        .hwpwm_ticks = period_ticks,
    };
    gpio_pwm_write(g, val);

    // Route output to pin
    gpio_peripheral(pin, p->ptype, 0);

    return g;
}

void
gpio_pwm_write(struct gpio_pwm g, uint32_t val)
{
    uint32_t r = DIV_ROUND_CLOSEST(val * g.hwpwm_ticks, MAX_PWM);
    *(volatile uint32_t*)g.reg = r;
}
