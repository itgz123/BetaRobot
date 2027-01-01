import json
import unittest
from fractions import Fraction as Q
from pathlib import Path

from reduce_qcqp import reduce_model


class Reduction(unittest.TestCase):
    def test_roller(self):
        model = json.loads(Path(__file__).with_name('roller_example.json').read_text())
        small = reduce_model(model)
        self.assertEqual(small['variables'], ['Fr'])
        self.assertEqual(small['objective'], {'Fr*Fr': '2'})
        self.assertEqual(small['recover'], {'Ft': {'Fr': '-1'}, 'drive': {'Fr': '1', '1': '5'}})
        self.assertEqual(small['eq'], [])
        self.assertEqual(len(small['le']), 3)
        for fr in range(-30, 31):
            drive = fr + 5
            original = (2 * fr**2 <= 800 and abs(drive) <= 18 and
                        Q(drive**2, 5) + 2 * drive <= 70)
            compact = all(Q(row.get('Fr*Fr', 0)) * fr**2 + Q(row.get('Fr', 0)) * fr +
                          Q(row.get('1', 0)) <= 0 for row in small['le'])
            self.assertEqual(original, compact)

    def test_chain_and_rank(self):
        small = reduce_model(dict(variables=['x', 'y', 'z', 't'], eliminate=['z', 'y'],
                                  eq=[{'z': 1, 'y': -1}, {'y': 1, 'x': 2, '1': -1},
                                      {'x': 1, 't': 1}, {'x': 2, 't': 2}],
                                  objective={'z*z': 1}, le=[{'x*x': 1, '1': -2}]))
        self.assertEqual(small['recover']['z'], {'x': '-2', '1': '1'})
        self.assertEqual(small['objective'], {'x*x': '4', 'x': '-4', '1': '1'})
        self.assertEqual(len(small['eq']), 1)
        self.assertEqual(small['le'], [{'x*x': '1', '1': '-2'}])

    def test_reject_invalid(self):
        for extra in [dict(eq=[{'x': 1}, {'x': 1, '1': 2}]), dict(le=[{'1': 1}]),
                      dict(le=[{'x': 1, '1': 2}, {'x': -1}]), dict(eq=[{'x*x': 1}]),
                      dict(le=[{'y': 1}]), dict(eliminate=['x'])]:
            with self.assertRaises(ValueError):
                reduce_model(dict(dict(variables=['x'], eliminate=[], objective={}), **extra))


if __name__ == '__main__':
    unittest.main()
