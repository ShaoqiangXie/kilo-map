import unittest

from height_sensor_driver.protocol import AsciiParser


class ProtocolTest(unittest.TestCase):
    def test_split_number_is_not_published_prematurely(self):
        parser = AsciiParser()
        self.assertEqual(parser.feed(b'Pressure = 101153 Height = -14.'), [])
        records = parser.feed(b'32\r\n')
        self.assertEqual([(s.pressure, s.height) for s in records], [(101153.0, -14.32)])
        self.assertEqual(parser.feed(b'\n'), [])

    def test_multiple_lines_units_and_exponents(self):
        records = AsciiParser().feed(
            b'Pressure = 101153 Height = 0\r\n'
            b'pressure = 1.013e3 hPa height = +.5 m\n')
        self.assertEqual([(s.pressure, s.height) for s in records],
                         [(101153.0, 0.0), (1013.0, 0.5)])

    def test_next_record_delimits_stream_without_newlines(self):
        parser = AsciiParser()
        records = parser.feed(b'Pressure=101153 Height=14.32Pressure=101154 Height=14.33')
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0].height, 14.32)
        self.assertEqual(parser.feed(b'\r')[0].height, 14.33)

    def test_noise_overflow_and_malformed_frames_recover(self):
        parser = AsciiParser(max_buffer=64)
        self.assertEqual(parser.feed(b'x' * 1000), [])
        self.assertLessEqual(len(parser.buffer), 64)
        records = parser.feed(
            b'Pressure=bad Height=2\nPressure=101153 Height=nan\n'
            b'Pressure=101153 Height=1e999\nPressure=101153 Height=2\n')
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0].height, 2.0)
        self.assertGreaterEqual(parser.invalid_records, 4)

    def test_invalid_ascii_does_not_join_digits(self):
        parser = AsciiParser()
        self.assertEqual(parser.feed(b'Pressure=101153 Height=1\xff2\n'), [])


if __name__ == '__main__':
    unittest.main()
