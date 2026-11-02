"""Sensor protocol, independent of ROS and serial hardware."""

from dataclasses import dataclass
import math
import re


ENTER_CONFIG = b'https://www.wit-motion.cn/\r\n'
RATE_10_HZ = bytes.fromhex('FF AA 09 00 00')
ZERO_HEIGHT = bytes.fromhex('FF AA 0D 03 00')
BAUD_COMMANDS = {
    9600: bytes.fromhex('FF AA 08 00 00'),
    115200: bytes.fromhex('FF AA 08 01 00'),
}
NUMBER = r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?'
RECORD = re.compile(
    rf'Pressure\s*=\s*({NUMBER})\s*(?:hPa|Pa)?\s*'
    rf'Height\s*=\s*({NUMBER})\s*(?:m)?\s*$', re.IGNORECASE,
)
HEADER = re.compile(r'Pressure\s*=', re.IGNORECASE)


@dataclass(frozen=True)
class Sample:
    pressure: float
    height: float
    raw: str


class AsciiParser:
    """Buffer partial reads; accept CR/LF or a following record as delimiter.

    A numeric field at the end of an unfinished read is never parsed early.
    Pressure units are selected by driver configuration, not guessed here.
    """

    def __init__(self, max_buffer=4096):
        self.max_buffer = max_buffer
        self.buffer = ''
        self.invalid_records = 0

    def feed(self, data):
        self.buffer += data.decode('ascii', errors='replace')
        samples = []
        while self.buffer:
            newline = re.search(r'[\r\n]', self.buffer)
            headers = list(HEADER.finditer(self.buffer))
            next_header = headers[1].start() if len(headers) > 1 else None
            if newline is not None and (next_header is None or newline.start() < next_header):
                end = newline.start()
                raw = self.buffer[:end].strip()
                self.buffer = self.buffer[end + 1:]
            elif next_header is not None:
                raw = self.buffer[:next_header].strip()
                self.buffer = self.buffer[next_header:]
            else:
                break
            if not raw:
                continue
            match = RECORD.search(raw)
            if match is None:
                self.invalid_records += 1
                continue
            pressure, height = map(float, match.groups())
            if not (math.isfinite(pressure) and math.isfinite(height)):
                self.invalid_records += 1
                continue
            samples.append(Sample(pressure, height, raw))
        if len(self.buffer) > self.max_buffer:
            # Keep a recent possible record, but never grow indefinitely on noise.
            headers = list(HEADER.finditer(self.buffer))
            if headers and len(self.buffer) - headers[-1].start() <= self.max_buffer:
                self.buffer = self.buffer[headers[-1].start():]
            else:
                self.buffer = ''
            self.invalid_records += 1
        return samples
