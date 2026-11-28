import array
import fcntl
import os
import termios
import tty

import duplex_base_bridge
from encoder_clock import EncoderClock


class ReadOnlySerial:
    def __init__(self, device, baudrate, *, timeout, write_timeout, exclusive):
        if (baudrate, timeout, exclusive) != (115200, 0, True):
            raise ValueError('Unexpected serial settings for stationary capture')
        self.fd = os.open(device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            tty.setraw(self.fd, termios.TCSANOW)
            attrs = termios.tcgetattr(self.fd)
            attrs[2] |= termios.CLOCAL
            attrs[2] &= ~(termios.CSTOPB | getattr(termios, 'CRTSCTS', 0))
            attrs[4] = attrs[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except BaseException:
            os.close(self.fd)
            raise

    @property
    def in_waiting(self):
        size = array.array('i', [0])
        fcntl.ioctl(self.fd, termios.FIONREAD, size, True)
        return size[0]

    def read(self, size):
        try:
            return os.read(self.fd, size)
        except BlockingIOError:
            return b''

    def write(self, data):
        raise OSError('Stationary capture opens the bottom controller serial port read-only')

    def close(self):
        os.close(self.fd)


if __name__ == '__main__':
    duplex_base_bridge.serial.Serial = ReadOnlySerial
    duplex_base_bridge.main(clock_factory=EncoderClock)
