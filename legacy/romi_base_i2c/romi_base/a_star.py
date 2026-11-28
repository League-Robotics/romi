"""I2C link to the Romi 32U4 running romi_ros_fw (see firmware/romi_ros_fw).

Same protocol as Pololu's pi/a_star.py: write the buffer offset, pause, then
read; the AVR's I2C hardware cannot take a fast write->read turnaround, and the
pauses also cover the Raspberry Pi's clock-stretching bug.
"""

import struct
import time

from smbus2 import SMBus, i2c_msg

ADDRESS = 20
FW_MAGIC = ord('R')

OFF_LEDS = 0          # yellow, green, red: 3 x bool
OFF_MOTORS = 6        # left, right: 2 x int16
OFF_PLAY = 24         # playNotes bool, then notes[14]
OFF_HEARTBEAT = 43    # uint8

# Bytes 3..45: buttons, motors, battery, analog, notes, encoders, heartbeat,
# magic, version.
STATUS_OFF = 3
STATUS_FMT = '<3?hhH6H?14shhBBB'
STATUS_LEN = struct.calcsize(STATUS_FMT)   # 43


class Status:
    __slots__ = ('buttons', 'battery_mv', 'analog', 'left', 'right',
                 'magic', 'version')


class AStar:
    def __init__(self, bus=1, address=ADDRESS, delay=0.0001):
        self.bus = SMBus(bus)
        self.address = address
        self.delay = delay
        self.heartbeat = 0

    def close(self):
        self.bus.close()

    def _read(self, offset, length):
        self.bus.i2c_rdwr(i2c_msg.write(self.address, [offset]))
        time.sleep(self.delay)
        msg = i2c_msg.read(self.address, length)
        self.bus.i2c_rdwr(msg)
        return bytes(msg)

    def _write(self, offset, data):
        self.bus.i2c_rdwr(i2c_msg.write(self.address, [offset, *data]))
        time.sleep(self.delay)

    def read_status(self):
        f = struct.unpack(STATUS_FMT, self._read(STATUS_OFF, STATUS_LEN))
        s = Status()
        s.buttons = f[0:3]
        s.battery_mv = f[5]
        s.analog = f[6:12]
        s.left, s.right = f[14], f[15]
        s.magic, s.version = f[17], f[18]
        return s

    def set_motors(self, left, right):
        """Command the motors and feed the firmware's watchdog."""
        self._write(OFF_MOTORS, struct.pack('<hh', left, right))
        self.heartbeat = (self.heartbeat + 1) & 0xFF
        self._write(OFF_HEARTBEAT, [self.heartbeat])

    def set_leds(self, yellow, green, red):
        self._write(OFF_LEDS, struct.pack('<3?', yellow, green, red))

    def play_notes(self, notes):
        data = notes.encode('ascii')[:13].ljust(14, b'\0')
        self._write(OFF_PLAY, struct.pack('<?14s', True, data))
