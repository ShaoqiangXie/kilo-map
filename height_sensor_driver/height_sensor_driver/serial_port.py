"""Small Linux/POSIX serial transport using only the Python standard library."""

import fcntl
import os
import select
import termios
import tty


def baud_constant(baudrate):
    value = getattr(termios, f'B{baudrate}', None)
    if value is None:
        raise ValueError(f'Unsupported host baudrate: {baudrate}')
    return value


class SerialPort:
    def __init__(self, path, baudrate):
        self.fd = None
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            # Prevent two instances from writing configuration to the same sensor.
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            tty.setraw(self.fd, termios.TCSANOW)
            attrs = termios.tcgetattr(self.fd)
            attrs[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE)
            attrs[2] &= ~getattr(termios, 'CRTSCTS', 0)
            attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
            attrs[6][termios.VMIN] = 1
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            self.set_baudrate(baudrate)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except Exception as exc:
            self.close()
            if isinstance(exc, termios.error):
                raise OSError(str(exc)) from exc
            raise

    def set_baudrate(self, baudrate):
        try:
            attrs = termios.tcgetattr(self.fd)
            attrs[4] = attrs[5] = baud_constant(baudrate)
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except termios.error as exc:
            raise OSError(str(exc)) from exc

    def read(self, max_bytes=65536):
        if not select.select([self.fd], [], [], 0)[0]:
            return b''
        try:
            data = os.read(self.fd, max_bytes)
        except BlockingIOError:
            return b''
        if not data:
            raise OSError('Serial device disconnected (EOF)')
        return data

    def write(self, data):
        if os.write(self.fd, data) != len(data):
            raise OSError('Incomplete serial command write')

    def close(self):
        if self.fd is not None:
            try:
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            except OSError:
                pass
            os.close(self.fd)
            self.fd = None
