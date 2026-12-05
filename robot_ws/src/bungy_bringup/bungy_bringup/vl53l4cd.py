"""Minimal VL53L4CD time-of-flight driver over Linux i2c-dev (no extra dependencies).

The register sequence is ported from Adafruit's CircuitPython driver (adafruit_vl53l4cd 1.3.6,
itself based on ST's ULD API). Ranging runs in continuous mode (inter-measurement 0) with a
configurable timing budget.

Also contains a small TCA9548A helper: when the kernel i2c-mux overlay is loaded each mux
channel is its own /dev/i2c-N bus; otherwise the channel is selected by writing to the mux.
"""
import fcntl
import os
import struct
import time

I2C_SLAVE = 0x0703
ADDRESS = 0x29

# Range status (register 0x89 & 0x1F) -> ST/Adafruit status code. 0 = valid.
_STATUS_MAP = [255, 255, 255, 5, 2, 4, 1, 7, 3, 0, 255, 255, 9, 255, 255, 255, 255, 255, 10,
               6, 255, 255, 11, 12]
STATUS_TEXT = {0: 'valid', 1: 'sigma high', 2: 'sigma low', 3: 'below min distance',
               4: 'phase out of limits', 5: 'hw fail', 6: 'no wrap check', 7: 'wrapped target',
               8: 'processing fail', 9: 'xtalk fail', 10: 'interrupt', 11: 'merged target',
               12: 'signal too weak', 255: 'other'}

_INIT_SEQ = bytes([  # registers 0x2D .. 0x87
    0x12, 0x00, 0x00, 0x11, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00,
    0x00, 0x00, 0xFF, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0B, 0x00, 0x00, 0x02,
    0x14, 0x21, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x38, 0xFF, 0x01,
    0x00, 0x08, 0x00, 0x00, 0x01, 0xCC, 0x07, 0x01, 0xF1, 0x05, 0x00, 0xA0, 0x00, 0x80, 0x08,
    0x38, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
    0x07, 0x05, 0x06, 0x06, 0x00, 0x00, 0x02, 0xC7, 0xFF, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00,
    0x00,
])
assert len(_INIT_SEQ) == 0x87 - 0x2D + 1


class I2CDevice:
    """One 7-bit address on /dev/i2c-<bus>; raises OSError(EBUSY) if a kernel driver owns it."""

    def __init__(self, bus, address):
        self.fd = os.open(f'/dev/i2c-{bus}', os.O_RDWR)
        try:
            fcntl.ioctl(self.fd, I2C_SLAVE, address)
        except OSError:
            os.close(self.fd)
            raise

    def write(self, data):
        os.write(self.fd, bytes(data))

    def read(self, n):
        return os.read(self.fd, n)

    def close(self):
        os.close(self.fd)


class Mux:
    """TCA9548A at 0x70 on bus `parent`. bus_for(ch) returns the bus number to use for a channel."""

    def __init__(self, parent=6, address=0x70):
        self.parent, self.address = parent, address
        self.sysfs = f'/sys/bus/i2c/devices/{parent}-{address:04x}'
        self.kernel = os.path.isdir(self.sysfs)
        self.dev = None if self.kernel else I2CDevice(parent, address)

    def present(self):
        if self.kernel:
            return True
        try:
            self.dev.read(1)
            return True
        except OSError:
            return False

    def bus_for(self, ch):
        if self.kernel:
            return int(os.path.basename(os.readlink(f'{self.sysfs}/channel-{ch}')).split('-')[1])
        self.dev.write([1 << ch])
        return self.parent


class VL53L4CD:
    def __init__(self, bus, address=ADDRESS, timing_budget_ms=50):
        self.dev = I2CDevice(bus, address)
        self.select = None  # optional callable run before every transaction (userspace mux)
        self.timing_budget_ms = timing_budget_ms

    # --- low level -------------------------------------------------------------------------
    def _w(self, reg, data):
        if self.select:
            self.select()
        self.dev.write(struct.pack('>H', reg) + bytes(data))

    def _r(self, reg, n=1):
        if self.select:
            self.select()
        self.dev.write(struct.pack('>H', reg))
        return self.dev.read(n)

    def model_id(self):
        return tuple(self._r(0x010F, 2))  # (0xEB, 0xAA) for the VL53L4CD

    def data_ready(self):
        polarity = 0 if self._r(0x0030)[0] & 0x10 else 1
        return (self._r(0x0031)[0] & 0x01) == polarity

    def _wait_ready(self, timeout=1.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.data_ready():
                return
            time.sleep(0.002)
        raise TimeoutError('VL53L4CD data ready timeout')

    def clear_interrupt(self):
        self._w(0x0086, [0x01])

    # --- setup -----------------------------------------------------------------------------
    def init(self):
        if self.model_id() != (0xEB, 0xAA):
            raise RuntimeError(f'not a VL53L4CD (model id {self.model_id()})')
        end = time.monotonic() + 1.0
        while self._r(0x00E5)[0] != 0x03:  # firmware booted
            if time.monotonic() > end:
                raise TimeoutError('VL53L4CD boot timeout')
            time.sleep(0.002)
        self._w(0x002D, _INIT_SEQ)
        self._w(0x0087, [0x21])  # VHV calibration: one continuous measurement
        self._wait_ready()
        self.clear_interrupt()
        self._w(0x0087, [0x00])
        self._w(0x0008, [0x09])
        self._w(0x000B, [0x00])
        self._w(0x0024, [0x05, 0x00])
        self._w(0x006C, [0, 0, 0, 0])  # inter-measurement 0 -> continuous mode
        self._set_timing_budget(self.timing_budget_ms)

    def _set_timing_budget(self, ms):
        osc = struct.unpack('>H', self._r(0x0006, 2))[0]
        if osc == 0:
            raise RuntimeError('VL53L4CD oscillator frequency is 0')
        budget_us = (ms * 1000 - 2500) << 12  # continuous mode
        macro_period_us = int(2304 * (1073741824.0 / osc)) >> 6
        for reg, mult in ((0x005E, 16), (0x0061, 12)):
            tmp = (macro_period_us * mult) >> 6
            ls = int((budget_us + (tmp >> 1)) / tmp - 1)
            ms_byte = 0
            while ls >> 8:
                ls >>= 1
                ms_byte += 1
            self._w(reg, struct.pack('>H', (ms_byte << 8) + (ls & 0xFF)))

    # --- ranging ---------------------------------------------------------------------------
    def start(self):
        self._w(0x0087, [0x21])

    def stop(self):
        self._w(0x0087, [0x00])

    def read(self, timeout=1.0):
        """Wait for the next measurement; returns (distance_mm, status) with status 0 = valid."""
        self._wait_ready(timeout)
        raw = self._r(0x0089)[0] & 0x1F
        status = _STATUS_MAP[raw] if raw < len(_STATUS_MAP) else 255
        dist = struct.unpack('>H', self._r(0x0096, 2))[0]
        self.clear_interrupt()
        return dist, status

    def close(self):
        self.dev.close()
