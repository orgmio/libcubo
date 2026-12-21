# SPDX-License-Identifier: GPL-2.0-only
from copy import deepcopy
import unittest
from tcp_report import validate


class ReportTests(unittest.TestCase):
    def setUp(self):
        self.sockets = "    cubo wscale:7,7 rtt:61.9/1.2 cwnd:500"
        self.data = {
            "start": {"tcp_mss_default": 1448},
            "end": {
                "sum_sent": {"bytes": 700000000},
                "sum_received": {"bits_per_second": 92e6},
                "sender_tcp_congestion": "cubo",
            },
            "intervals": [
                {"sum": {"start": i, "seconds": 1, "bits_per_second": 93e6, "retransmits": 2}}
                for i in range(60)
            ],
        }

    def test_steady(self):
        validate(self.data, self.sockets)

    def test_slowdown(self):
        for start, end in [(2, 6), (7, 15), (16, 23), (24, 36), (48, 60)]:
            with self.subTest(start=start):
                data = deepcopy(self.data)
                for item in data["intervals"][start:end]:
                    item["sum"]["bits_per_second"] = 10e6
                with self.assertRaises(ValueError):
                    validate(data, self.sockets)

    def test_wrong_socket(self):
        with self.assertRaises(ValueError):
            validate(self.data, "cubic cwnd:500")
        self.data["end"]["sender_tcp_congestion"] = "cubic"
        with self.assertRaises(ValueError):
            validate(self.data, self.sockets)

    def test_bad_receiver(self):
        self.data["end"]["sum_received"]["bits_per_second"] = 20e6
        with self.assertRaisesRegex(ValueError, "receiver"):
            validate(self.data, self.sockets)

    def test_missing_time(self):
        for value in (12, float("nan")):
            self.data["intervals"][10]["sum"]["start"] = value
            with self.assertRaisesRegex(ValueError, "irregular"):
                validate(self.data, self.sockets)

    def test_incomplete_or_invalid(self):
        self.data["intervals"].pop()
        with self.assertRaises(ValueError):
            validate(self.data, self.sockets)
        self.data["intervals"][0]["sum"]["bits_per_second"] = float("nan")
        with self.assertRaisesRegex(ValueError, "invalid rate"):
            validate(self.data, self.sockets)


if __name__ == "__main__":
    unittest.main()
