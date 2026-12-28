# Excelitas CaliPile (TPiS) i2c based infrared temperature sensors support
#
# Copyright (C) 2026  Timofey Titovets <nefelim4ag@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from . import bus

######################################################################
# Compatible Sensors:
#       TPiS 1T 1086 L5.5 - Untested
#       TPiS 1S 1385      - Untested
######################################################################

CALIPILE_I2C_ADDR = 0x0c
GENERAL_CALL_ADDR = 0x00
CMD_RELOAD_ADDR = 0x04

REG_TPOBJECT = 0x01
REG_EEPROM_CTRL = 0x1f
REG_EEPROM = 0x20

EEPROM_SIZE = 32
EEPROM_READ_ENABLE = 0x80
EEPROM_PROTOCOL = 3
# Sensor may stretch the clock on each byte, so use short transfers
EEPROM_CHUNK = 8

REPORT_TIME = .300

TPOBJECT_MAX = 0x1ffff
KELVIN_OFFSET = 273.15

# Radiation exponent for each eeprom LOOKUP# value
LOOKUP_EXPONENTS = {1: 3.8, 2: 4.2}

# Decode and validate the factory calibration stored in the sensor
class CaliPileEEPROM:
    def __init__(self, data):
        self.data = data = bytearray(data)
        self.protocol = data[0]
        self.checksum = self._get_u16(1)
        self.calc_checksum = (sum(data) - data[1] - data[2]) & 0xffff
        self.bau = data[3]
        self.date = "%04d-%02d-%02d" % (2015 + (data[4] >> 4), data[4] & 0x0f,
                                        data[5] & 0x1f)
        self.sensor_id = (data[6] << 16) | (data[7] << 8) | data[8]
        self.lookup = data[9]
        self.ptat25 = self._get_u16(10) & 0x7fff
        self.m = self._get_u16(12) / 100.
        self.u0 = self._get_u16(14) + 32768
        self.uout1 = self._get_u16(16) * 2
        self.tobj1 = data[18]
        self.slave_addr = data[31]
    def _get_u16(self, pos):
        return (self.data[pos] << 8) | self.data[pos + 1]
    def check(self):
        if self.checksum != self.calc_checksum:
            return "invalid EEPROM checksum"
        if self.protocol != EEPROM_PROTOCOL:
            return "unknown EEPROM protocol %d" % (self.protocol,)
        if self.lookup not in LOOKUP_EXPONENTS:
            return "unknown EEPROM LOOKUP# %d" % (self.lookup,)
        if not self.m or self.uout1 <= self.u0 or self.tobj1 <= 25:
            return "invalid EEPROM calibration"
        return None
    def format(self):
        lines = ["EEPROM: %s" % (
            " ".join(["%02x" % (d,) for d in self.data]),)]
        lines.append("PROTOCOL=%d CHKSUM=0x%04x (calculated 0x%04x)" % (
            self.protocol, self.checksum, self.calc_checksum))
        lines.append("BAU#=%02d DATE=%s ID=%d LOOKUP#=%d ADDR=0x%02x" % (
            self.bau, self.date, self.sensor_id, self.lookup, self.slave_addr))
        lines.append("PTAT25=%d M=%.2f U0=%d UOUT1=%d TOBJ1=%d" % (
            self.ptat25, self.m, self.u0, self.uout1, self.tobj1))
        return "\n".join(lines)

class CaliPile:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.reactor = self.printer.get_reactor()
        self.i2c = bus.MCU_I2C_from_config(
            config, default_addr=CALIPILE_I2C_ADDR, default_speed=100000)
        self.mcu = self.i2c.get_mcu()
        # After power up the sensor only responds to the general call address
        sw_pins = None
        if config.get('i2c_software_scl_pin', None) is not None:
            ppins = self.printer.lookup_object("pins")
            sw_pins = tuple([
                ppins.lookup_pin(config.get('i2c_software_%s_pin' % (name,)),
                                 share_type='i2c_software_%s_pin' % (name,)
                                 )['pin']
                for name in ['scl', 'sda']])
        self.general_call = bus.MCU_I2C(
            self.mcu, self.i2c.bus, GENERAL_CALL_ADDR, self.i2c.speed, sw_pins)
        # Configuration
        self.emissivity = config.getfloat('emissivity', 1., above=0., maxval=1.)
        # State
        self.eeprom = None
        self.exponent = self.scale = 0.
        self.temp = self.sensor_temp = 0.
        self.min_temp = self.max_temp = 0.
        self.raw = (0, 0)
        self._callback = None
        self.sample_timer = self.reactor.register_timer(self._sample)
        self.printer.add_object("calipile " + self.name, self)
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command("CALIPILE_DUMP", "SENSOR", self.name,
                                   self.cmd_CALIPILE_DUMP,
                                   desc=self.cmd_CALIPILE_DUMP_help)
    # Temperature sensor interface
    def setup_minmax(self, min_temp, max_temp):
        self.min_temp = min_temp
        self.max_temp = max_temp
    def setup_callback(self, cb):
        self._callback = cb
    def get_report_time_delta(self):
        return REPORT_TIME
    # Sensor access
    def _read_reg(self, reg, count):
        params = self.i2c.i2c_read([reg], count)
        if params is None:
            raise self.printer.command_error(
                "calipile %s: i2c read failed" % (self.name,))
        return bytearray(params['response'])
    def _read_eeprom(self):
        self.i2c.i2c_write([REG_EEPROM_CTRL, EEPROM_READ_ENABLE])
        data = bytearray()
        for pos in range(0, EEPROM_SIZE, EEPROM_CHUNK):
            data += self._read_reg(REG_EEPROM + pos, EEPROM_CHUNK)
        self.i2c.i2c_write([REG_EEPROM_CTRL, 0x00])
        return CaliPileEEPROM(data)
    def _read_raw(self):
        d = self._read_reg(REG_TPOBJECT, 4)
        tp_object = (d[0] << 9) | (d[1] << 1) | (d[2] >> 7)
        tp_ambient = ((d[2] & 0x7f) << 8) | d[3]
        return tp_object, tp_ambient
    # Temperature calculation (see "Calculation of the Object Temperature")
    def _setup_calibration(self, eeprom):
        self.exponent = LOOKUP_EXPONENTS[eeprom.lookup]
        k = ((eeprom.uout1 - eeprom.u0)
             / ((eeprom.tobj1 + KELVIN_OFFSET)**self.exponent
                - (25. + KELVIN_OFFSET)**self.exponent))
        self.scale = 1. / (k * self.emissivity)
        self.eeprom = eeprom
    def _calc_temps(self, tp_object, tp_ambient):
        eeprom = self.eeprom
        t_sensor = (25. + KELVIN_OFFSET
                    + (tp_ambient - eeprom.ptat25) / eeprom.m)
        radiation = ((tp_object - eeprom.u0) * self.scale
                     + t_sensor**self.exponent)
        t_object = max(0., radiation)**(1. / self.exponent)
        return t_object - KELVIN_OFFSET, t_sensor - KELVIN_OFFSET
    def _handle_connect(self):
        if self.mcu.is_fileoutput():
            return
        # Request sensor to load its i2c address (takes up to 300us)
        self.general_call.i2c_write([CMD_RELOAD_ADDR])
        self.reactor.pause(self.reactor.monotonic() + .001)
        eeprom = self._read_eeprom()
        logging.info("calipile %s:\n%s", self.name, eeprom.format())
        err = eeprom.check()
        if err is not None:
            raise self.printer.config_error("calipile %s: %s\n%s" % (
                self.name, err, eeprom.format()))
        self._setup_calibration(eeprom)
        # Measurements are stable 250ms after power up
        self.reactor.update_timer(self.sample_timer,
                                  self.reactor.monotonic() + .250)
    def _sample(self, eventtime):
        if self.printer.is_shutdown():
            return self.reactor.NEVER
        try:
            self.raw = tp_object, tp_ambient = self._read_raw()
        except self.printer.command_error as e:
            logging.exception("calipile %s: Error reading data", self.name)
            self.printer.invoke_shutdown(str(e))
            return self.reactor.NEVER
        if not tp_object or tp_object >= TPOBJECT_MAX:
            self.printer.invoke_shutdown(
                "calipile %s: sensor out of range (raw value %d)"
                % (self.name, tp_object))
            return self.reactor.NEVER
        self.temp, self.sensor_temp = self._calc_temps(tp_object, tp_ambient)
        if self.temp < self.min_temp or self.temp > self.max_temp:
            self.printer.invoke_shutdown(
                "calipile %s: temperature %0.1f outside range of %0.1f:%.01f"
                % (self.name, self.temp, self.min_temp, self.max_temp))
            return self.reactor.NEVER
        measured_time = self.reactor.monotonic()
        if self._callback is not None:
            print_time = self.mcu.estimated_print_time(measured_time)
            self._callback(print_time, self.temp)
        return measured_time + REPORT_TIME
    def get_status(self, eventtime):
        return {
            'temperature': round(self.temp, 2),
            'sensor_temperature': round(self.sensor_temp, 2),
        }
    cmd_CALIPILE_DUMP_help = "Report CaliPile EEPROM and raw measurement"
    def cmd_CALIPILE_DUMP(self, gcmd):
        if self.mcu.is_fileoutput():
            return
        eeprom = self._read_eeprom()
        tp_object, tp_ambient = self._read_raw()
        msg = "calipile %s:\n%s\nTPOBJECT=%d TPAMBIENT=%d" % (
            self.name, eeprom.format(), tp_object, tp_ambient)
        if self.eeprom is not None:
            t_object, t_sensor = self._calc_temps(tp_object, tp_ambient)
            msg += "\nobject=%.2f sensor=%.2f (exponent=%.3f)" % (
                t_object, t_sensor, self.exponent)
        gcmd.respond_info(msg)

def load_config(config):
    # Register sensor
    pheaters = config.get_printer().lookup_object("heaters")
    pheaters.add_sensor_factory("CaliPile", CaliPile)
