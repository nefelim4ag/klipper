// Hardware overvoltage cutoff of a PWM output on samd51 and same5x
//
// Copyright (C) 2026  Timofey Titovets <nefelim4ag@gmail.com>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/armcm_boot.h" // armcm_enable_irq
#include "command.h" // DECL_COMMAND
#include "internal.h" // GPIO
#include "sched.h" // try_shutdown

// The analog comparator output is routed (via the event system) to
// the non-recoverable fault input of the PWM timer.  The timer forces
// the PWM pin low without any software involvement.

#ifdef TCC3

#define PWM_PIN GPIO('B', 17) // TCC3/WO1
#define SENSE_PIN GPIO('A', 6) // AC/AIN2
#define FAULT_EVSYS_CHANNEL 0

void
AC_Handler(void)
{
    // The timer is already stopped - only need to report the event
    AC->INTENCLR.reg = AC_INTENCLR_COMP0;
    AC->INTFLAG.reg = AC_INTFLAG_COMP0;
    try_shutdown("PWM overvoltage");
}

void
command_config_pwm_overvoltage(uint32_t *args)
{
    uint32_t level = args[2];
    if (args[0] != PWM_PIN || args[1] != SENSE_PIN || level > 63)
        shutdown("Invalid pwm overvoltage config");

    // Force PWM pin low on a fault (registers are locked once timer enabled)
    enable_pclock(TCC3_GCLK_ID, ID_TCC3);
    if (TCC3->CTRLA.reg & TCC_CTRLA_ENABLE)
        shutdown("PWM overvoltage must be configured before PWM");
    TCC3->DRVCTRL.reg = TCC_DRVCTRL_NRE1;
    TCC3->EVCTRL.reg = TCC_EVCTRL_TCEI0 | TCC_EVCTRL_EVACT0_FAULT;

    // Reset comparator
    enable_pclock(AC_GCLK_ID, ID_AC);
    AC->CTRLA.reg = AC_CTRLA_SWRST;
    while (AC->SYNCBUSY.reg & AC_SYNCBUSY_SWRST)
        ;
    AC->CALIB.reg = AC_CALIB_BIAS0(GET_FUSE(AC_FUSES_BIAS0));

    // Compare pin to (level + 1) / 64 of VDDANA
    gpio_peripheral(SENSE_PIN, 'B', 0);
    AC->EVCTRL.reg = AC_EVCTRL_COMPEO0;
    AC->SCALER[0].reg = AC_SCALER_VALUE(level);
    AC->COMPCTRL[0].reg = (
        AC_COMPCTRL_MUXPOS_PIN2 | AC_COMPCTRL_MUXNEG_VSCALE
        | AC_COMPCTRL_SPEED_HIGH | AC_COMPCTRL_INTSEL_RISING
        | AC_COMPCTRL_HYSTEN | AC_COMPCTRL_HYST_HYST50 | AC_COMPCTRL_ENABLE);
    while (AC->SYNCBUSY.reg & AC_SYNCBUSY_COMPCTRL0)
        ;
    AC->CTRLA.reg = AC_CTRLA_ENABLE;
    while (AC->SYNCBUSY.reg & AC_SYNCBUSY_ENABLE)
        ;
    while (!(AC->STATUSB.reg & AC_STATUSB_READY0))
        ;

    // Route comparator output to timer fault
    MCLK->APBBMASK.reg |= MCLK_APBBMASK_EVSYS;
    EVSYS->Channel[FAULT_EVSYS_CHANNEL].CHANNEL.reg = (
        EVSYS_CHANNEL_EVGEN(EVSYS_ID_GEN_AC_COMP_0)
        | EVSYS_CHANNEL_PATH_ASYNCHRONOUS);
    EVSYS->USER[EVSYS_ID_USER_TCC3_EV_0].reg = FAULT_EVSYS_CHANNEL + 1;

    // Report faults
    AC->INTFLAG.reg = AC_INTFLAG_COMP0;
    AC->INTENSET.reg = AC_INTENSET_COMP0;
    armcm_enable_irq(AC_Handler, AC_IRQn, 2);
    if (AC->STATUSA.reg & AC_STATUSA_STATE0)
        shutdown("PWM overvoltage");
}
DECL_COMMAND(command_config_pwm_overvoltage,
             "config_pwm_overvoltage pwm_pin=%u sense_pin=%u level=%c");

#endif
