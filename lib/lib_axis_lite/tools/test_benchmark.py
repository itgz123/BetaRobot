"""无需硬件的基准测试回归。运行 python3 tools/test_benchmark.py。"""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import benchmark as bm
from common import Recording


def recording(x, mode):
    """按 500 Hz 生成协议有效的运行帧。"""
    t = np.arange(len(x)) * 0.002
    x[:, 15] = t
    x[:, 23] = (1 << 23) | (1 << 18) | (1 << 17) | (2 << 12) | (1 << 11) | (mode << 4)
    return Recording(
        Path("synthetic.csv"), x, t, t, t, np.arange(len(x)), np.ones(len(t), bool), {"period_us": 2000}
    )


class BenchmarkTest(unittest.TestCase):
    def test_trajectory_inference(self):
        # 两档各往返 2、1 次，四个台阶，端点和停留均与实车不同。
        def leg(start, end, marker, hold):
            x = np.zeros((200 + hold, 24))
            x[:, 4] = end
            x[:200, 4] = np.linspace(start, end, 200, endpoint=False)
            x[:200, 5] = (end - start) / 0.4
            x[:, 14] = marker
            x[:, 17] = x[:, 4]
            x[:, 1] = x[:, 17] + 0.002 * np.sin(np.arange(len(x)))
            x[:, 4] = x[:, 1]
            return x

        parts = [leg(a, b, k, 60) for k in (1, 1, 2) for a, b in [(1.7, 1.1), (1.1, 1.7)]]
        parts += [
            leg(a, b, -k, 90) for k, (a, b) in enumerate([(1.7, 1.4), (1.4, 1.1), (1.1, 1.4), (1.4, 1.7)], 1)
        ]
        parts.append(leg(1.7, 1.1, 1, 0)[:90])
        r = recording(np.vstack(parts), bm.BENCHMARK)
        name, ref, actual = bm._coordinates(r, "auto")
        self.assertEqual(name, "encoder")
        scans = bm._rounds(r, ref, bm.BENCHMARK)
        self.assertEqual(len(scans), 1)
        metrics, legs, _, _ = bm._measure(r, actual, scans)
        self.assertEqual(len(legs), 6)
        self.assertAlmostEqual(legs[0]["hold_s"], 0.12)
        self.assertNotIn("level_3", metrics)
        tables = {"steps": [], "sine": []}
        bm._extras(r, ref, actual, scans, "test", tables)
        self.assertEqual(len(tables["steps"]), 4)
        self.assertAlmostEqual(tables["steps"][2]["hold_s"], 0.18)


if __name__ == "__main__":
    unittest.main()
