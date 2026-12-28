# Calibration of single switch resonant induction heaters
#
# Copyright (C) 2026  Timofey Titovets <nefelim4ag@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import bisect, logging, math, struct
import mathutil
from . import bulk_sensor

# The pulses are far apart so that the coil stops ringing between them.
# The cycle_time is not a multiple of the adc clock, so that the samples
# get evenly spread over the whole cycle.
CYCLE_TIME = .000250146
SAMPLE_TIME = .000150
BATCH_NUM = 24
SETTLE_TIME = .010
IDLE_SAMPLES = 480
PEAK_SAMPLES = 2880
FIT_SAMPLES = 40000

MIN_ON_TIME = .0000015
MAX_ON_TIME = .000009
MAX_ON_STEP = 1.1
# When running continuously the coil needs more time to ring back to
# zero than it does after a single pulse
OFF_TIME_SCALE = 1.2
DUMP_FILE = "/tmp/induction_calibrate.csv"

# After the switch turns off the drain voltage is a half sine around the
# supply voltage. Find its duration from the time spent above a set of
# voltages. (The later ringing is always below twice the supply voltage.)
def calc_off_time(values, supply, peak, cycle_time):
    amplitude = peak - supply
    low = 2.1 * supply
    high = supply + .93 * amplitude
    if low > supply + .75 * amplitude:
        raise ValueError("Peak voltage %.1fV is too low for a %.1fV supply"
                         % (peak, supply))
    # Find best fit for: time_above = angle / omega
    values = sorted(values)
    eqs = []
    ans = []
    for i in range(12):
        level = low + (high - low) * i / 11.
        count = len(values) - bisect.bisect_right(values, level)
        eqs.append([2. * math.acos((level - supply) / amplitude)])
        ans.append([cycle_time * count / len(values)])
    inv_omega = mathutil.solve_linear_equations(eqs, ans)[0][0]
    max_err = max([abs(a[0] - e[0] * inv_omega) for e, a in zip(eqs, ans)])
    off_time = (math.pi + 2. * math.asin(supply / amplitude)) * inv_omega
    return off_time, max_err

class InductionHeater:
    def __init__(self, config):
        self.printer = config.get_printer()
        # Voltage sensing
        self.sense_scale = config.getfloat('sense_scale', above=0.)
        self.max_voltage = config.getfloat('max_voltage', 90., above=0.,
                                           maxval=self.sense_scale)
        # Setup pins
        ppins = self.printer.lookup_object('pins')
        sense_params = ppins.lookup_pin(config.get('sense_pin'))
        cutoff_params = ppins.lookup_pin(config.get('cutoff_pin'))
        if cutoff_params['chip'] is not sense_params['chip']:
            raise config.error("induction_heater pins must be on the same mcu")
        self.mcu = mcu = sense_params['chip']
        self.sense_pin = sense_params['pin']
        self.cutoff_pin = cutoff_params['pin']
        self.oid = mcu.create_oid()
        self.query_cmd = None
        # The heater section controls the coil
        self.heater_name = config.get('heater', 'extruder')
        self.heater = self.mcu_pwm = None
        self._check_heater_config(config)
        # The cutoff must be configured prior to the heater pin
        mcu.register_config_callback(self._build_config)
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.last_pwm_time = 0.
        # Measurements (messages are received in a background thread)
        self.bulk_queue = bulk_sensor.BulkDataQueue(
            mcu, "analog_in_state oid=%c next_clock=%u values=%*s", self.oid)
        self.inv_adc_max = 0.
        # Thread for file access and data analysis
        aio = self.printer.load_object(config, 'aio_executor')
        self.executor = aio.allocate_executor("induction")
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command("INDUCTION_CALIBRATE",
                               self.cmd_INDUCTION_CALIBRATE,
                               desc=self.cmd_INDUCTION_CALIBRATE_help)
    def _check_heater_config(self, config):
        hconfig = config.getsection(self.heater_name)
        ppins = self.printer.lookup_object('pins')
        self.pwm_pin = ppins.parse_pin(hconfig.get('heater_pin'))['pin']
        pheaters = self.printer.load_object(config, 'heaters')
        if self.heater_name.split()[-1] in pheaters.heaters:
            raise config.error("Section [induction_heater] must be placed"
                               " before [%s]" % (self.heater_name,))
        # A reduced on time would turn the switch on before the coil
        # voltage rings back to zero, so only on/off control is possible
        if hconfig.get('control') != 'watermark':
            raise config.error("Induction heater %s must use"
                               " 'control: watermark'" % (self.heater_name,))
        if not hconfig.getboolean('hardware_pwm', False):
            raise config.error("Induction heater %s must use"
                               " 'hardware_pwm: True'" % (self.heater_name,))
        # The on time is limited as the supply is shorted if it is too long
        self.cycle_time = hconfig.getfloat('pwm_cycle_time', above=0.,
                                           maxval=CYCLE_TIME)
        hconfig.getfloat('max_power', above=0.,
                         maxval=min(1., MAX_ON_TIME / self.cycle_time))
    def _handle_connect(self):
        pheaters = self.printer.lookup_object('heaters')
        self.heater = pheaters.lookup_heater(self.heater_name.split()[-1])
        self.mcu_pwm = self.heater.mcu_pwm
        if self.mcu_pwm.get_mcu() is not self.mcu:
            raise self.printer.config_error(
                "induction_heater pins must be on the same mcu")
    def _build_config(self):
        mcu = self.mcu
        level = int(64. * self.max_voltage / self.sense_scale + .5) - 1
        mcu.add_config_cmd(
            "config_pwm_overvoltage pwm_pin=%s sense_pin=%s level=%d"
            % (self.pwm_pin, self.cutoff_pin, max(0, min(63, level))))
        mcu.add_config_cmd("config_analog_in oid=%d pin=%s"
                           % (self.oid, self.sense_pin))
        self.inv_adc_max = 1. / mcu.get_constant_float("ADC_MAX")
        self.query_cmd = mcu.lookup_command(
            "query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c"
            " rest_ticks=%u bytes_per_report=%c"
            " min_value=%hu max_value=%hu range_check_count=%c")
    # Voltage sampling
    def _pull_values(self, start_time):
        # Return the voltages measured after the given start_time
        rest_ticks = self.mcu.seconds_to_clock(SAMPLE_TIME)
        scale = self.sense_scale * self.inv_adc_max
        values = []
        for params in self.bulk_queue.pull_queue():
            data = params['values']
            count = len(data) // 2
            next_clock = self.mcu.clock32_to_clock64(params['next_clock'])
            first_time = self.mcu.clock_to_print_time(
                next_clock - count * rest_ticks)
            if first_time >= start_time:
                values.extend([v * scale for v in struct.unpack(
                    '<%dH' % (count,), data)])
        return values
    def _start_sampling(self):
        curtime = self.printer.get_reactor().monotonic()
        print_time = self.mcu.estimated_print_time(curtime) + .100
        # Also verify the voltage here (in case the cutoff isn't working)
        max_adc = int(math.ceil(self.max_voltage
                                / (self.sense_scale * self.inv_adc_max)))
        self.bulk_queue.clear_queue()
        self.query_cmd.send([
            self.oid, self.mcu.print_time_to_clock(print_time), 0, 1,
            self.mcu.seconds_to_clock(SAMPLE_TIME), BATCH_NUM * 2,
            0, max_adc, 1])
    def _stop_sampling(self):
        self.query_cmd.send([self.oid, 0, 0, 0, 0, 0, 0, 0, 0])
    def _set_on_time(self, on_time):
        curtime = self.printer.get_reactor().monotonic()
        print_time = max(self.mcu.estimated_print_time(curtime) + .100,
                         self.last_pwm_time + self.mcu.min_schedule_time())
        self.mcu_pwm.set_pwm(print_time, on_time / CYCLE_TIME)
        self.last_pwm_time = print_time
        return print_time
    def _measure(self, on_time, count):
        # Obtain voltage samples while pulsing the coil with given on_time
        reactor = self.printer.get_reactor()
        start_time = self._set_on_time(on_time) + SETTLE_TIME
        next_update = reactor.monotonic() + .500
        end_time = reactor.monotonic() + 2. * count * SAMPLE_TIME + 2.
        values = []
        while len(values) < count:
            curtime = reactor.pause(reactor.monotonic() + .050)
            if self.printer.is_shutdown():
                raise self.printer.command_error("Induction heater shutdown")
            if curtime > end_time:
                raise self.printer.command_error(
                    "Timeout reading induction heater voltage")
            if on_time and curtime > next_update:
                # Avoid pwm max_duration timeout
                self._set_on_time(on_time)
                next_update = curtime + .500
            values.extend(self._pull_values(start_time))
        return values
    # Data analysis (called from executor thread)
    def _analyze(self, values, supply, on_time):
        with open(DUMP_FILE, "w") as f:
            f.write("#supply=%.3f on_time=%.9f cycle_time=%.9f\n"
                    % (supply, on_time, CYCLE_TIME))
            f.write("\n".join(["%.3f" % (v,) for v in values]) + "\n")
        peak = max(values)
        off_time, fit_err = calc_off_time(values, supply, peak, CYCLE_TIME)
        # The voltage must reach zero for the switch to be able to turn on
        zero_time = (CYCLE_TIME * sum([v < 2. for v in values]) / len(values)
                     - on_time)
        return peak, off_time, fit_err, zero_time
    # Calibration
    def _find_on_time(self, gcmd, supply, target):
        # Slowly raise on_time until the target voltage is reached
        on_time = MIN_ON_TIME
        prev_peak = 0.
        while 1:
            peak = max(self._measure(on_time, PEAK_SAMPLES))
            logging.info("induction_heater: on_time=%.9f peak=%.3f",
                         on_time, peak)
            gcmd.respond_info("on_time: %.3fus peak: %.1fV"
                              % (on_time * 1000000., peak))
            if peak > 1.05 * self.max_voltage:
                raise gcmd.error("Voltage above max_voltage without a cutoff")
            if peak < 1.3 * supply:
                raise gcmd.error("Coil is not ringing (peak %.1fV)" % (peak,))
            if peak < .95 * prev_peak:
                raise gcmd.error("Peak voltage is not rising with on_time")
            if peak >= .98 * target:
                return on_time
            if on_time >= MAX_ON_TIME:
                raise gcmd.error("Unable to reach %.1fV" % (target,))
            prev_peak = peak
            # The peak above supply grows at most linearly with on_time
            step = max(1.01, min(MAX_ON_STEP,
                                 (target - supply) / (peak - supply)))
            on_time = min(MAX_ON_TIME, on_time * step)
    def _calibrate(self, gcmd, target):
        supply_values = sorted(self._measure(0., IDLE_SAMPLES))
        supply = supply_values[len(supply_values) // 2]
        gcmd.respond_info("Supply voltage: %.2fV" % (supply,))
        if supply < 8.:
            raise gcmd.error("No supply voltage on the sense_pin")
        on_time = self._find_on_time(gcmd, supply, target)
        values = self._measure(on_time, FIT_SAMPLES)
        self._set_on_time(0.)
        try:
            peak, off_time, fit_err, zero_time = self.executor.submit(
                self._analyze, values, supply, on_time)
        except (ValueError, OSError) as e:
            raise gcmd.error("Unable to analyze coil data: %s" % (str(e),))
        logging.info("induction_heater: supply=%.3f peak=%.3f on_time=%.9f"
                     " off_time=%.9f fit_err=%.9f zero_time=%.9f",
                     supply, peak, on_time, off_time, fit_err, zero_time)
        if fit_err > .1 * off_time:
            raise gcmd.error("Unexpected coil waveform (error %.3fus)"
                             % (fit_err * 1000000.,))
        if zero_time < .0000002:
            raise gcmd.error("Coil voltage does not return to zero")
        cycle_time = on_time + off_time * OFF_TIME_SCALE
        max_power = "%.6f" % (on_time / cycle_time,)
        configfile = self.printer.lookup_object('configfile')
        configfile.set(self.heater_name, 'pwm_cycle_time',
                       "%.9f" % (cycle_time,))
        configfile.set(self.heater_name, 'max_power', max_power)
        gcmd.respond_info(
            "Peak: %.1fV off_time: %.3fus (error %.3fus)\n"
            "Samples written to %s\n"
            "pwm_cycle_time: %.9f max_power: %s\n"
            "The SAVE_CONFIG command will update the printer config file\n"
            "with the above and restart the printer."
            % (peak, off_time * 1000000., fit_err * 1000000., DUMP_FILE,
               cycle_time, max_power))
    cmd_INDUCTION_CALIBRATE_help = "Find timing of an induction heater coil"
    def cmd_INDUCTION_CALIBRATE(self, gcmd):
        target = gcmd.get_float('TARGET', .9 * self.max_voltage, above=0.,
                                maxval=.95 * self.max_voltage)
        if abs(self.cycle_time - CYCLE_TIME) > .000000001:
            raise gcmd.error("Calibration requires 'pwm_cycle_time: %.9f'"
                             " and 'max_power: %.3f' in section [%s]"
                             % (CYCLE_TIME, MIN_ON_TIME / CYCLE_TIME,
                                self.heater_name))
        if self.mcu.is_fileoutput():
            return
        curtime = self.printer.get_reactor().monotonic()
        if self.heater.get_temp(curtime)[1]:
            raise gcmd.error("Heater must be off during calibration")
        # Wait for any pwm update already scheduled by the heater
        self.last_pwm_time = (self.mcu.estimated_print_time(curtime)
                              + self.heater.get_pwm_delay())
        self._start_sampling()
        try:
            self._calibrate(gcmd, target)
        finally:
            if not self.printer.is_shutdown():
                self._set_on_time(0.)
                self._stop_sampling()

def load_config(config):
    return InductionHeater(config)
