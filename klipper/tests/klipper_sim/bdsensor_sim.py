# Simulated bed and sensor for running BDsensor.py inside real Klipper.
#
# Test only. Loaded by [bdsensor_sim], which must come before [BDsensor].
# Klipper runs in batch mode, where homing moves never stop early, so the
# true nozzle height is tracked here as an offset from Klipper's Z.
import importlib
import logging
import types


class BDsensorSim:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.offset = 0.
        self.raw_mode = self.contact = False
        self.bd = importlib.import_module('extras.BDsensor')
        self.bd.time = types.SimpleNamespace(sleep=lambda delay: None)
        self._patch_sensor(self.bd.BDsensorEndstopWrapper)
        self._patch_homing()
        self.printer.register_event_handler('klippy:connect', self._connect)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('SIM_CHECK', self.cmd_SIM_CHECK)

    def _z(self):
        return self.printer.lookup_object('toolhead').get_position()[2]

    def _patch_sensor(self, cls):
        sim, home_start, home_wait = self, cls.home_start, cls.home_wait

        def sim_home_start(sensor, *args, **kwargs):
            # The MCU is told what to stop on: 1 = contact, else 0.01mm units
            send = sensor._home_cmd.send

            def spy(data, **kw):
                if data[3]:     # sample_count, 0 when homing is switched off
                    sim.stop_on = data[-1]
                return send(data, **kw)
            sensor._home_cmd = types.SimpleNamespace(send=spy)
            try:
                return home_start(sensor, *args, **kwargs)
            finally:
                sensor._home_cmd = types.SimpleNamespace(send=send)

        def sim_home_wait(sensor, *args):
            res = home_wait(sensor, *args)
            sim.contact = sim.stop_on == 1
            sim.offset = sim._z() - (0. if sim.contact else sim.stop_on / 100.)
            return res

        def sim_version(sensor, *args):
            sensor.bdversion, sensor.switch_mode = 'V1.2b', 1
        cls.home_start, cls.home_wait = sim_home_start, sim_home_wait
        cls.BD_version = sim_version
        cls.I2C_BD_send = lambda sensor, cmd, data=0: sim._i2c(int(cmd))

    def _i2c(self, cmd):
        if cmd == self.bd.CMD_DISTANCE_RAWDATA_TYPE:
            self.raw_mode = True
        elif cmd == self.bd.CMD_DISTANCE_MODE:
            self.raw_mode = False
        elif cmd == self.bd.CMD_READ_DATA:
            height = max(self._z() - self.offset, 0.)
            if self.raw_mode:
                return min(int(round(200 + height * 250)), 1023)
            return min(int(round(height * 100)), 390)
        return 0

    def _patch_homing(self):
        sim = self
        cls = importlib.import_module('extras.homing').HomingMove
        homing_move = cls.homing_move

        def sim_homing_move(hmove, pos, speed, *args, **kwargs):
            res = homing_move(hmove, pos, speed, *args, **kwargs)
            sensor = sim.printer.lookup_object('probe').mcu_probe
            if sensor in hmove.get_mcu_endstops():
                logging.info("SIM move %s %.1f", 'contact' if sim.contact
                             else 'contactless', speed)
            return res
        cls.homing_move = sim_homing_move

    def _connect(self):
        toolhead = self.printer.lookup_object('toolhead')
        probe = self.printer.lookup_object('probe')
        reactor = self.printer.get_reactor()
        set_position, dwell = toolhead.set_position, toolhead.dwell
        estimated_print_time = toolhead.mcu.estimated_print_time

        def sim_set_position(*args, **kwargs):
            before = self._z()
            set_position(*args, **kwargs)
            self.offset += self._z() - before

        # A fast scan waits for real time to pass, which batch mode lacks
        def sim_dwell(delay):
            dwell(delay)
            if probe.rapid_scan:
                reactor.pause(reactor.monotonic() + .001)

        def sim_print_time(eventtime):
            if probe.rapid_scan:
                return toolhead.print_time + .001
            return estimated_print_time(eventtime)
        toolhead.set_position, toolhead.dwell = sim_set_position, sim_dwell
        toolhead.mcu.estimated_print_time = sim_print_time

    def cmd_SIM_CHECK(self, gcmd):
        z = self._z()
        logging.info("SIM check %s z=%.4f nozzle=%.4f", gcmd.get('NAME'),
                     z, z - self.offset)


def load_config(config):
    return BDsensorSim(config)
