# Support for the INA226 I2C current/voltage/power monitor
#
# Copyright (C) 2026 Niclas Eisenhut
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, math
from . import bus

INA226_I2C_ADDR_DEFAULT = 0x40

REG_CONFIG  = 0x00
REG_SHUNT   = 0x01
REG_BUS     = 0x02
REG_POWER   = 0x03
REG_CURRENT = 0x04
REG_CALIB   = 0x05
REG_MASK    = 0x06
REG_ALERT   = 0x07
REG_MFG_ID  = 0xFE
REG_DIE_ID  = 0xFF

EXPECTED_MFG_ID = 0x5449
EXPECTED_DIE_ID = 0x2260

CONFIG_RST           = 0x8000
CONFIG_RESERVED_BITS = 0x4000
CONFIG_MODE_CONT_SB  = 0x0007
MASK_OVF             = 0x0004

SHUNT_LSB_V = 2.5e-6
BUS_LSB_V   = 1.25e-3
SHUNT_FULL_SCALE_V = 0.08192
CAL_CONSTANT = 0.00512

AVG_TO_BITS = {
    1: 0, 4: 1, 16: 2, 64: 3,
    128: 4, 256: 5, 512: 6, 1024: 7,
}

CT_TO_BITS = {
    0.140: 0, 0.204: 1, 0.332: 2, 0.588: 3,
    1.1:   4, 2.116: 5, 4.156: 6, 8.244: 7,
}


def _select_bits(value, table, name, config):
    if value not in table:
        valid = ", ".join(str(k) for k in sorted(table.keys()))
        raise config.error(
            "Invalid %s '%s' for ina226 (valid: %s)"
            % (name, value, valid))
    return table[value]


class INA226:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.reactor = self.printer.get_reactor()
        self.simulate = config.getboolean('simulate', False)
        if self.simulate:
            self.i2c = None
            config.get('i2c_mcu', None)
            config.get('i2c_bus', None)
            config.getint('i2c_address', None)
            config.getint('i2c_speed', None)
            config.get('i2c_software_scl_pin', None)
            config.get('i2c_software_sda_pin', None)
        else:
            self.i2c = bus.MCU_I2C_from_config(
                config, default_addr=INA226_I2C_ADDR_DEFAULT,
                default_speed=100000)

        self.shunt_resistance = config.getfloat(
            'shunt_resistance', above=0.)
        default_max = SHUNT_FULL_SCALE_V / self.shunt_resistance
        self.max_current = config.getfloat(
            'max_current', default_max, above=0.)
        if self.max_current * self.shunt_resistance > SHUNT_FULL_SCALE_V:
            raise config.error(
                "ina226 %s: max_current %.3f A * shunt_resistance %.6f ohm"
                " exceeds shunt full-scale %.4f V"
                % (self.name, self.max_current, self.shunt_resistance,
                   SHUNT_FULL_SCALE_V))

        avg = config.getint('averaging', 1)
        vbus_ct = config.getfloat('bus_conversion_time', 1.1)
        vshunt_ct = config.getfloat('shunt_conversion_time', 1.1)
        avg_bits = _select_bits(avg, AVG_TO_BITS, 'averaging', config)
        vbus_bits = _select_bits(vbus_ct, CT_TO_BITS,
                                 'bus_conversion_time', config)
        vshunt_bits = _select_bits(vshunt_ct, CT_TO_BITS,
                                   'shunt_conversion_time', config)
        self.config_word = (CONFIG_RESERVED_BITS
                            | (avg_bits << 9)
                            | (vbus_bits << 6)
                            | (vshunt_bits << 3)
                            | CONFIG_MODE_CONT_SB)

        self.current_lsb = self.max_current / 32768.
        self.power_lsb = 25. * self.current_lsb
        cal = int(CAL_CONSTANT / (self.current_lsb * self.shunt_resistance))
        if cal <= 0 or cal > 0xFFFF:
            raise config.error(
                "ina226 %s: computed calibration %d out of range"
                % (self.name, cal))
        self.calibration = cal

        self.poll_interval = config.getfloat(
            'poll_interval', 1.0, minval=0.05)

        self.min_voltage = config.getfloat('min_voltage', None)
        self.max_voltage = config.getfloat('max_voltage', None)
        self.min_current = config.getfloat('min_current', None)
        self.max_current_limit = config.getfloat('max_current_limit', None)

        self.voltage = 0.
        self.current = 0.
        self.power = 0.
        self.shunt_voltage = 0.

        self.printer.add_object("ina226 " + self.name, self)
        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command(
            "QUERY_INA226", "NAME", self.name,
            self.cmd_QUERY_INA226,
            desc="Report the latest INA226 readings")

        self.sample_timer = self.reactor.register_timer(self._sample)

    def _read_reg(self, reg):
        params = self.i2c.i2c_read([reg], 2)
        data = bytearray(params['response'])
        if len(data) < 2:
            raise self.printer.command_error(
                "ina226 %s: short I2C response (%d bytes)"
                % (self.name, len(data)))
        return (data[0] << 8) | data[1]

    def _write_reg(self, reg, value):
        self.i2c.i2c_write([reg, (value >> 8) & 0xFF, value & 0xFF])

    @staticmethod
    def _to_signed(word):
        return word - 0x10000 if word & 0x8000 else word

    def _handle_connect(self):
        if self.simulate:
            logging.info(
                "ina226 %s: SIMULATE mode (no I2C); calib=0x%04x"
                " current_lsb=%.6f A power_lsb=%.6f W",
                self.name, self.calibration,
                self.current_lsb, self.power_lsb)
            self.reactor.update_timer(self.sample_timer, self.reactor.NOW)
            return
        try:
            self._write_reg(REG_CONFIG, CONFIG_RST)
            self.reactor.pause(self.reactor.monotonic() + 0.001)
            mfg = self._read_reg(REG_MFG_ID)
            die = self._read_reg(REG_DIE_ID)
        except Exception as e:
            raise self.printer.config_error(
                "ina226 %s: I2C error during init: %s"
                % (self.name, str(e)))
        if mfg != EXPECTED_MFG_ID or die != EXPECTED_DIE_ID:
            raise self.printer.config_error(
                "ina226 %s: ID mismatch (mfg=0x%04x die=0x%04x);"
                " expected 0x%04x / 0x%04x"
                % (self.name, mfg, die,
                   EXPECTED_MFG_ID, EXPECTED_DIE_ID))
        self._write_reg(REG_CONFIG, self.config_word)
        self._write_reg(REG_CALIB, self.calibration)
        logging.info(
            "ina226 %s: initialized; R_shunt=%.6f ohm, max_current=%.3f A,"
            " current_lsb=%.6f A, power_lsb=%.6f W, calib=0x%04x,"
            " config=0x%04x",
            self.name, self.shunt_resistance, self.max_current,
            self.current_lsb, self.power_lsb,
            self.calibration, self.config_word)
        self.reactor.update_timer(self.sample_timer, self.reactor.NOW)

    def _check_bounds(self):
        if self.min_voltage is not None and self.voltage < self.min_voltage:
            self.printer.invoke_shutdown(
                "ina226 %s: voltage %.3f V below min_voltage %.3f V"
                % (self.name, self.voltage, self.min_voltage))
        if self.max_voltage is not None and self.voltage > self.max_voltage:
            self.printer.invoke_shutdown(
                "ina226 %s: voltage %.3f V above max_voltage %.3f V"
                % (self.name, self.voltage, self.max_voltage))
        if self.min_current is not None and self.current < self.min_current:
            self.printer.invoke_shutdown(
                "ina226 %s: current %.3f A below min_current %.3f A"
                % (self.name, self.current, self.min_current))
        if (self.max_current_limit is not None
                and self.current > self.max_current_limit):
            self.printer.invoke_shutdown(
                "ina226 %s: current %.3f A above max_current_limit %.3f A"
                % (self.name, self.current, self.max_current_limit))

    def _sample(self, eventtime):
        if self.simulate:
            t = eventtime
            self.voltage = 24.0 + 0.15 * math.sin(t * 0.5)
            self.current = 1.5 + 0.8 * math.sin(t * 0.31 + 1.0)
            self.shunt_voltage = self.current * self.shunt_resistance
            self.power = self.voltage * self.current
            self._check_bounds()
            return eventtime + self.poll_interval
        try:
            shunt_raw = self._to_signed(self._read_reg(REG_SHUNT))
            bus_raw = self._read_reg(REG_BUS)
            current_raw = self._to_signed(self._read_reg(REG_CURRENT))
            power_raw = self._read_reg(REG_POWER)
            mask = self._read_reg(REG_MASK)
        except Exception:
            logging.exception("ina226 %s: read failed", self.name)
            return eventtime + self.poll_interval

        self.shunt_voltage = shunt_raw * SHUNT_LSB_V
        self.voltage = bus_raw * BUS_LSB_V
        self.current = current_raw * self.current_lsb
        self.power = power_raw * self.power_lsb
        if mask & MASK_OVF:
            logging.warning("ina226 %s: math overflow flag set", self.name)

        self._check_bounds()
        return eventtime + self.poll_interval

    def get_status(self, eventtime):
        return {
            'voltage': round(self.voltage, 4),
            'current': round(self.current, 4),
            'power': round(self.power, 4),
            'shunt_voltage': round(self.shunt_voltage, 6),
        }

    def cmd_QUERY_INA226(self, gcmd):
        gcmd.respond_info(
            "ina226 %s: voltage=%.3f V current=%.3f A power=%.3f W"
            " shunt=%.6f V"
            % (self.name, self.voltage, self.current,
               self.power, self.shunt_voltage))


def load_config_prefix(config):
    return INA226(config)
