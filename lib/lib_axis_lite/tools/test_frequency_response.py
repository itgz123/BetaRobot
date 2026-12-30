"""频率响应的返回比、带宽与无效频点测试。"""

import unittest
import numpy as np
from test_benchmark import recording
import frequency_response as frf


def torque_sweep():
    """用已知复返回比生成固定参考录波。控制回路包含随位置变化的补偿量。"""
    parts = []
    for f, db, angle in [(1, 6, -120), (2, -6, -150), (4, -12, -210)]:
        x = np.zeros((3000, 24))
        d = 0.1 * np.exp(2j * np.pi * f * np.arange(len(x)) * 0.002)
        loop = 10 ** (db / 20) * np.exp(1j * np.deg2rad(angle))
        returned = (-loop * d / (1 + loop)).real
        x[:, 12] = d.real
        x[:, 8] = 0.2 + 0.1 * returned
        x[:, 11] = 0.9 * returned
        x[:, 14] = f
        parts.append(x)
    return recording(np.concatenate(parts), frf.TORQUE_SWEEP)


class FrequencyResponseTest(unittest.TestCase):
    def test_injected_margins(self):
        rows, rejected = frf._sweep(torque_sweep(), frf.TORQUE_SWEEP)
        self.assertFalse(rejected)
        _, m = frf.summarize(rows, loop=True)
        self.assertAlmostEqual(m["pm_deg"], 45)
        self.assertAlmostEqual(m["gm_db"], 9)
        self.assertAlmostEqual(m["gain_cross_hz"], np.sqrt(2))
        self.assertAlmostEqual(m["phase_cross_hz"], np.sqrt(8))

    def test_gap_and_saturation(self):
        r = torque_sweep()
        r.data[3600, 16] = 1
        rows, rejected = frf._sweep(r, frf.TORQUE_SWEEP)
        self.assertEqual(rejected, [2])
        _, m = frf.summarize(rows, loop=True, rejected=rejected)
        self.assertTrue(np.isnan(m["gm_db"]) and np.isnan(m["pm_deg"]))

    def test_no_margins_from_tracking(self):
        r = torque_sweep()
        r.data[:, 4] = r.data[:, 12]
        r.data[:, 1] = r.data[:, 4] * np.repeat([1, 10 ** (-6 / 20), 0.3], 3000)
        r.data[:, 12] = 0
        rows, _ = frf._sweep(r, frf.POSITION_SWEEP)
        _, m = frf.summarize(rows)
        self.assertAlmostEqual(m["bandwidth_hz"], np.sqrt(2))
        self.assertTrue(np.isnan(m["gm_db"]) and np.isnan(m["pm_deg"]))
        self.assertFalse(frf._sweep(r, frf.TORQUE_SWEEP)[0])


if __name__ == "__main__":
    unittest.main()
