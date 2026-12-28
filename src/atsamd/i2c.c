// i2c support on samd
//
// Copyright (C) 2019  Florian Heilmann <Florian.Heilmann@gmx.net>
// Copyright (C) 2018-2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "board/misc.h" // timer_is_before
#include "internal.h" // enable_pclock
#include "command.h" // shutdown
#include "gpio.h" // i2c_setup
#include "sched.h" // sched_shutdown
#include "i2ccmds.h" // I2C_BUS_SUCCESS

#define TIME_RISE 125ULL // 125 nanoseconds
#define I2C_FREQ      100000
#define I2C_FREQ_FAST 400000

// Enable the peripheral and force the bus into the idle state
static void
i2c_enable(SercomI2cm *si)
{
    si->CTRLA.reg |= SERCOM_I2CM_CTRLA_ENABLE;
    while (si->SYNCBUSY.reg & SERCOM_I2CM_SYNCBUSY_ENABLE)
        ;
    si->STATUS.reg = SERCOM_I2CM_STATUS_BUSSTATE(1);
    while (si->SYNCBUSY.reg & SERCOM_I2CM_SYNCBUSY_SYSOP)
        ;
}

static void
i2c_init(uint32_t bus, uint32_t rate, SercomI2cm *si)
{
    static uint8_t have_run_init;
    if (have_run_init & (1<<bus))
        return;
    have_run_init |= 1<<bus;

    // Configure i2c
    si->CTRLA.reg = 0;
    uint32_t areg = (SERCOM_I2CM_CTRLA_LOWTOUTEN
                     | SERCOM_I2CM_CTRLA_INACTOUT(3)
                     | SERCOM_I2CM_CTRLA_MODE(5));
    si->CTRLA.reg = areg;
    uint32_t freq = sercom_get_pclock_frequency(bus);
    uint32_t baud = 0;
    if (rate < I2C_FREQ_FAST) {
        baud = (freq/I2C_FREQ - 10 - freq*TIME_RISE/1000000000) / 2;
    } else {
        baud = (freq/I2C_FREQ_FAST - 10 - freq*TIME_RISE/1000000000) / 2;
    }
    si->BAUD.reg = baud;
    i2c_enable(si);
}

struct i2c_config
i2c_setup(uint32_t bus, uint32_t rate, uint8_t addr)
{
    Sercom *sercom = sercom_enable_pclock(bus);
    sercom_i2c_pins(bus);
    SercomI2cm *si = &sercom->I2CM;
    i2c_init(bus, rate, si);
    return (struct i2c_config){ .si=si, .addr=addr<<1 };
}

// Wait for the MB (address/data sent) or SB (data received) flag
static int
i2c_wait(SercomI2cm *si, uint32_t flag, uint32_t timeout)
{
    for (;;) {
        uint32_t intflag = si->INTFLAG.reg, status = si->STATUS.reg;
        // The MB flag is also set on errors (even if waiting for SB)
        if (intflag & SERCOM_I2CM_INTFLAG_MB) {
            if (status & (SERCOM_I2CM_STATUS_BUSERR
                          | SERCOM_I2CM_STATUS_ARBLOST))
                return I2C_BUS_TIMEOUT;
            if (status & SERCOM_I2CM_STATUS_RXNACK)
                return I2C_BUS_NACK;
        }
        if (intflag & flag)
            return I2C_BUS_SUCCESS;
        if (!timer_is_before(timer_read_time(), timeout))
            return I2C_BUS_TIMEOUT;
    }
}

static int
i2c_start(SercomI2cm *si, uint8_t addr, uint32_t flag, uint32_t timeout)
{
    si->ADDR.reg = addr;
    return i2c_wait(si, flag, timeout);
}

static int
i2c_send_byte(SercomI2cm *si, uint8_t b, uint32_t timeout)
{
    si->DATA.reg = b;
    return i2c_wait(si, SERCOM_I2CM_INTFLAG_MB, timeout);
}

// Issue a bus command (2=read next byte, 3=stop) after sending ACK or NACK
static void
i2c_command(SercomI2cm *si, uint32_t cmd, uint32_t ackact)
{
    si->CTRLB.reg = ackact;
    si->CTRLB.reg = ackact | SERCOM_I2CM_CTRLB_CMD(cmd);
    while (si->SYNCBUSY.reg & SERCOM_I2CM_SYNCBUSY_SYSOP)
        ;
}

// Release the bus after an error
static void
i2c_abort(SercomI2cm *si, int ret)
{
    if (ret != I2C_BUS_TIMEOUT) {
        i2c_command(si, 3, SERCOM_I2CM_CTRLB_ACKACT);
        return;
    }
    // Bus state is unknown - restart the peripheral
    si->CTRLA.reg &= ~SERCOM_I2CM_CTRLA_ENABLE;
    while (si->SYNCBUSY.reg & SERCOM_I2CM_SYNCBUSY_ENABLE)
        ;
    i2c_enable(si);
}

// Send start, address, and data (without a stop)
static int
i2c_do_write(SercomI2cm *si, uint8_t addr, uint8_t write_len, uint8_t *write
             , uint32_t timeout)
{
    int ret = i2c_start(si, addr, SERCOM_I2CM_INTFLAG_MB, timeout);
    if (ret == I2C_BUS_NACK)
        return I2C_BUS_START_NACK;
    while (write_len-- && ret == I2C_BUS_SUCCESS)
        ret = i2c_send_byte(si, *write++, timeout);
    return ret;
}

int
i2c_write(struct i2c_config config, uint8_t write_len, uint8_t *write)
{
    SercomI2cm *si = (SercomI2cm *)config.si;
    uint32_t timeout = timer_read_time() + timer_from_us(5000);

    int ret = i2c_do_write(si, config.addr, write_len, write, timeout);
    if (ret != I2C_BUS_SUCCESS)
        i2c_abort(si, ret);
    else
        i2c_command(si, 3, 0);
    return ret;
}

int
i2c_read(struct i2c_config config, uint8_t reg_len, uint8_t *reg
         , uint8_t read_len, uint8_t *read)
{
    SercomI2cm *si = (SercomI2cm *)config.si;
    uint32_t timeout = timer_read_time() + timer_from_us(5000);
    int ret;

    if (reg_len) {
        // Write the register
        ret = i2c_do_write(si, config.addr, reg_len, reg, timeout);
        if (ret != I2C_BUS_SUCCESS)
            goto abrt;
    }

    // Start/re-start in read mode (this also receives the first byte)
    ret = i2c_start(si, config.addr | 0x01, SERCOM_I2CM_INTFLAG_SB, timeout);
    if (ret == I2C_BUS_NACK)
        ret = I2C_BUS_START_READ_NACK;
    if (ret != I2C_BUS_SUCCESS)
        goto abrt;
    for (;;) {
        *read++ = si->DATA.reg;
        if (!--read_len)
            break;
        // ACK this byte and read the next one
        i2c_command(si, 2, 0);
        ret = i2c_wait(si, SERCOM_I2CM_INTFLAG_SB, timeout);
        if (ret != I2C_BUS_SUCCESS)
            goto abrt;
    }
    // NACK last byte and stop
    i2c_command(si, 3, SERCOM_I2CM_CTRLB_ACKACT);
    return I2C_BUS_SUCCESS;
abrt:
    i2c_abort(si, ret);
    return ret;
}
