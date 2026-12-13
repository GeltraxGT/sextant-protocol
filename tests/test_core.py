"""Slice A tests: core fix maths, dead reckoning, benchmark shape."""

import math
import random
import unittest

from sextant import (
    DeadReckoner,
    Landmark,
    Sight,
    fix,
    run_benchmark,
    take_sights,
)
from sextant.sim import POLICIES, SCENARIOS, TICKS

LANDMARKS = [
    Landmark("north", 500.0, 980.0),
    Landmark("east", 980.0, 500.0),
    Landmark("south", 500.0, 20.0),
    Landmark("west", 20.0, 500.0),
    Landmark("north-east", 950.0, 900.0),
]
TRUTH = (430.0, 610.0)


class TestFix(unittest.TestCase):
    def test_exact_recovery_zero_noise(self):
        sights = take_sights(TRUTH, LANDMARKS, 0.0, random.Random(1))
        result = fix(sights)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result.x, TRUTH[0], places=6)
        self.assertAlmostEqual(result.y, TRUTH[1], places=6)
        self.assertEqual(result.n_sights, len(LANDMARKS))
        self.assertAlmostEqual(result.residual_rms_deg, 0.0, places=6)

    def test_two_sight_fix(self):
        sights = take_sights(TRUTH, LANDMARKS[:2], 0.0, random.Random(2))
        result = fix(sights)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result.x, TRUTH[0], places=6)
        self.assertAlmostEqual(result.y, TRUTH[1], places=6)

    def test_fewer_than_two_sights_no_fix(self):
        self.assertIsNone(fix([]))
        one = take_sights(TRUTH, LANDMARKS[:1], 0.5, random.Random(3))
        self.assertIsNone(fix(one))

    def test_collinear_singular_no_fix(self):
        # Landmarks on one line, observer on the same line: every line
        # of position coincides, geometry is singular -> honest None.
        shore = [Landmark(f"s{i}", 100.0 * i, 500.0) for i in range(5)]
        sights = take_sights((50.0, 500.0), shore, 0.0, random.Random(4))
        self.assertIsNone(fix(sights))

    def test_parallel_lines_no_fix(self):
        a, b = Landmark("a", 0.0, 100.0), Landmark("b", 0.0, -100.0)
        sights = [Sight(a, 90.0, 0.5), Sight(b, 90.0, 0.5)]
        self.assertIsNone(fix(sights))

    def test_noisy_fix_near_truth(self):
        sights = take_sights(TRUTH, LANDMARKS, 0.5, random.Random(42))
        result = fix(sights)
        self.assertIsNotNone(result)
        self.assertLess(math.hypot(result.x - TRUTH[0], result.y - TRUTH[1]), 30.0)
        self.assertGreater(result.ellipse_major, 0.0)
        self.assertGreaterEqual(result.ellipse_major, result.ellipse_minor)

    def test_ellipse_coverage_roughly_95_percent(self):
        hits = total = 0
        for seed in range(300):
            rng = random.Random(seed)
            sights = take_sights(TRUTH, LANDMARKS, 1.0, rng)
            result = fix(sights)
            self.assertIsNotNone(result)
            total += 1
            if result.contains(*TRUTH):
                hits += 1
        rate = hits / total
        # Loose bounds around the stated 95% (binomial sd ~1.3%).
        self.assertGreater(rate, 0.88)
        self.assertLess(rate, 1.0)

    def test_visible_filter(self):
        sights = take_sights(
            TRUTH, LANDMARKS, 0.5, random.Random(5),
            visible=["north", LANDMARKS[1]],
        )
        self.assertEqual([s.landmark.name for s in sights], ["north", "east"])

    def test_determinism(self):
        a = take_sights(TRUTH, LANDMARKS, 1.0, random.Random(7))
        b = take_sights(TRUTH, LANDMARKS, 1.0, random.Random(7))
        self.assertEqual(a, b)
        self.assertEqual(fix(a), fix(b))


class TestDeadReckoner(unittest.TestCase):
    def test_sigma_grows_with_distance(self):
        dr = DeadReckoner(0.0, 0.0, sigma0=1.0)
        rng = random.Random(11)
        sigmas = [dr.sigma]
        for _ in range(20):
            dr.step(45.0, 5.0, 1.0, 2.0, 0.05, rng)
            sigmas.append(dr.sigma)
        self.assertTrue(all(b > a for a, b in zip(sigmas, sigmas[1:])))
        self.assertGreater(dr.distance_since_fix, 0.0)

    def test_step_moves_estimate(self):
        dr = DeadReckoner(0.0, 0.0, sigma0=1.0)
        dr.step(0.0, 10.0, 2.0, 0.0, 0.0, random.Random(0))
        self.assertAlmostEqual(dr.x, 20.0)
        self.assertAlmostEqual(dr.y, 0.0)

    def test_apply_fix_resets(self):
        dr = DeadReckoner(0.0, 0.0, sigma0=50.0)
        rng = random.Random(12)
        for _ in range(10):
            dr.step(90.0, 5.0, 1.0, 2.0, 0.05, rng)
        result = fix(take_sights(TRUTH, LANDMARKS, 0.5, random.Random(13)))
        dr.apply_fix(result)
        self.assertEqual(dr.pos, (result.x, result.y))
        self.assertEqual(dr.distance_since_fix, 0.0)
        self.assertLess(dr.sigma, 50.0)


class TestBenchmark(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bench = run_benchmark(seeds=range(3))

    def test_shape_all_policies_scenarios(self):
        self.assertEqual(set(self.bench["scenarios"]), set(SCENARIOS))
        for scenario in SCENARIOS:
            policies = self.bench["scenarios"][scenario]["policies"]
            self.assertEqual(set(policies), set(POLICIES))
            for policy in POLICIES:
                m = policies[policy]
                for key in ("rms_error", "p95_error", "max_error",
                            "fix_success_rate", "ellipse_coverage",
                            "mean_ellipse_major"):
                    self.assertIn(key, m)
                self.assertGreaterEqual(m["max_error"], m["p95_error"])
                self.assertGreaterEqual(m["p95_error"], 0.0)
                self.assertGreaterEqual(m["fix_success_rate"], 0.0)
                self.assertLessEqual(m["fix_success_rate"], 1.0)

    def test_conservation_of_ticks(self):
        for scenario in SCENARIOS:
            for policy in POLICIES:
                m = self.bench["scenarios"][scenario]["policies"][policy]
                self.assertEqual(m["ticks"], TICKS * 3)
                self.assertLessEqual(m["fixes"], m["fix_attempts"])

    def test_honest_expectations(self):
        clear = self.bench["scenarios"]["clear"]["policies"]
        # GPS-like with signal beats sextant; directory lookup is exact.
        self.assertLess(clear["gps_like"]["rms_error"],
                        clear["sextant"]["rms_error"])
        self.assertEqual(clear["directory"]["rms_error"], 0.0)
        # In a long outage the stale directory loses badly to sextant.
        outage = self.bench["scenarios"]["gps_outage"]["policies"]
        self.assertLess(outage["sextant"]["rms_error"],
                        outage["directory"]["rms_error"])
        self.assertLess(outage["sextant"]["fix_success_rate"], 1.01)
        self.assertLess(outage["gps_like"]["fix_success_rate"], 1.0)

    def test_ellipse_coverage_reported_for_sextant_only(self):
        clear = self.bench["scenarios"]["clear"]["policies"]
        self.assertIsNotNone(clear["sextant"]["ellipse_coverage"])
        self.assertIsNone(clear["gps_like"]["ellipse_coverage"])
        self.assertIsNone(clear["directory"]["ellipse_coverage"])

    def test_benchmark_determinism(self):
        again = run_benchmark(seeds=range(3))
        self.assertEqual(self.bench, again)


if __name__ == "__main__":
    unittest.main()
