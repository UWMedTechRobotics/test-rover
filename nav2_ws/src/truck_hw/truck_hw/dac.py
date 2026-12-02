"""DAC backends. write({'steering': 0..1, 'throttle': 0..1}); positions are fractions of the
DAC's full scale: VDD by default, or 4.096 V with the MCP4728's internal reference
(dac.reference: internal, as on the Orange Pi truck; see mcp4728_multi_write).

Frames are built by pure functions (unit-tested against the datasheet bit layout). The I2C DACs
keep their last output when the program stops or the Pi freezes, so a hardware watchdog is
needed as well: see README_real_truck.md.
"""


def code12(position):
    if not 0.0 <= position <= 1.0:
        raise ValueError(f'position {position} is outside 0..1')
    return round(position * 4095)


# MCP4728 data byte 1: VREF (bit 7) 0 = VDD, 1 = internal 2.048 V; PD1 PD0 (bits 6-5) 00 = on;
# GAIN (bit 4) 0 = x1, 1 = x2 (internal reference only). Internal + x2 = 4.096 V full scale,
# independent of the supply (what car_control.py and the Pi truck's saved neutral use).
INTERNAL_4V096 = 0b10010000


def _config_bits(internal):
    return INTERNAL_4V096 if internal else 0


def mcp4728_multi_write(values, internal=False):
    """MCP4728 multi-write frame, values: {channel 0-3: position}. UDAC 0.

    Reference VDD with gain 1 (default), or internal 4.096 V (internal=True). The reference bit is
    written every time: the chip ships using its internal 2.048 V reference.
    """
    frame = []
    for channel, position in values.items():
        if channel not in (0, 1, 2, 3):
            raise ValueError(f'MCP4728 channel {channel} is not 0-3')
        code = code12(position)
        frame += [0b01000000 | channel << 1, _config_bits(internal) | code >> 8, code & 0xFF]
    return frame


def mcp4728_save(channel, position, internal=False):
    """MCP4728 single write to DAC and EEPROM (the power-up output), same reference choice."""
    code = code12(position)
    return [0b01011000 | channel << 1, _config_bits(internal) | code >> 8, code & 0xFF]


def mcp4725_write(position):
    code = code12(position)
    return [code >> 8, code & 0xFF]


def mcp4725_save(position):
    code = code12(position)
    return [0b01100000, code >> 4, (code & 0xF) << 4]


class MockDac:
    def __init__(self, cfg=None):
        self.positions = {}

    def write(self, positions):
        for p in positions.values():
            code12(p)
        self.positions.update(positions)

    def save_power_up(self, positions):
        self.write(positions)

    def close(self):
        pass


class I2cDac:
    def __init__(self, cfg):
        try:
            from smbus2 import SMBus, i2c_msg
        except ImportError as error:
            raise RuntimeError('smbus2 is missing: sudo apt install python3-smbus2') from error
        self.i2c_msg = i2c_msg
        self.addresses = cfg['addresses']
        self.bus = SMBus(int(cfg['i2c_bus']))

    def send(self, address, frame):
        self.bus.i2c_rdwr(self.i2c_msg.write(int(address), frame))

    def close(self):
        self.bus.close()


class Mcp4728(I2cDac):
    def __init__(self, cfg):
        self.channels = {k: int(v) for k, v in cfg['channels'].items()}
        if self.channels['steering'] == self.channels['throttle']:
            raise ValueError('steering and throttle use the same DAC channel')
        reference = cfg.get('reference', 'vdd')
        if reference not in ('vdd', 'internal'):
            raise ValueError(f"dac.reference must be 'vdd' or 'internal', not {reference!r}")
        self.internal = reference == 'internal'
        super().__init__(cfg)

    def write(self, positions):
        frame = mcp4728_multi_write({self.channels[k]: p for k, p in positions.items()},
                                    self.internal)
        self.send(self.addresses['steering'], frame)

    def save_power_up(self, positions):
        import time
        for name, position in positions.items():
            self.send(self.addresses['steering'],
                      mcp4728_save(self.channels[name], position, self.internal))
            time.sleep(0.1)  # EEPROM write time, 50 ms maximum


class Mcp4725(I2cDac):
    def __init__(self, cfg):
        if cfg['addresses']['steering'] == cfg['addresses']['throttle']:
            raise ValueError('mcp4725 needs a different address for steering and throttle')
        super().__init__(cfg)

    def write(self, positions):
        for name, position in positions.items():
            self.send(self.addresses[name], mcp4725_write(position))

    def save_power_up(self, positions):
        import time
        for name, position in positions.items():
            self.send(self.addresses[name], mcp4725_save(position))
            time.sleep(0.1)


BACKENDS = {'mock': MockDac, 'mcp4728': Mcp4728, 'mcp4725': Mcp4725}


def open_dac(cfg, calibrated):
    backend = cfg['backend']
    if backend not in BACKENDS:
        raise ValueError(f'dac.backend must be one of {sorted(BACKENDS)}, not {backend!r}')
    if backend != 'mock' and not calibrated:
        raise RuntimeError('truck_hw.yaml says calibrated: false. Measure the MEASURE values with '
                           '`ros2 run truck_hw dac_tool` first.')
    return BACKENDS[backend](cfg)
