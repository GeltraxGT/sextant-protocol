"""Benchmark simulation for the Sextant Protocol (research toy).

A vessel moves on a seeded waypoint course at constant speed for T
ticks.  Four localisation policies run on *identical* seeded truth
and noise traces (all noise is pre-generated per tick, so no policy
gets luckier draws than another):

- ``sextant``: bearing fix every K ticks from visible landmarks,
  dead reckoning between fixes.
- ``gps_like``: precise fix (small sigma) every tick, except during
  outage windows where it dead-reckons with no fixes.
- ``directory``: exact position lookup every tick while the directory
  is reachable; unreachable means no fix at all and the stale
  last-known position is held (no dead reckoning).
- ``sextant_sparse``: sextant ablation -- half the landmarks and
  twice the fix interval.

Scenarios stress different failure modes.  Honest expectation:
GPS-like wins whenever it has signal, sextant wins the outage,
collinear geometry inflates ellipses or fails outright, and dead
reckoning drifts.  The numbers say whatever they say.

Everything here is a labelled simulation: flat 2-D world, known
landmark positions, Gaussian noise.  Stdlib only, deterministic.
"""

from __future__ import annotations

import math
import random

from .core import ELLIPSE_SCALE_95, DeadReckoner, Landmark, fix, take_sights

POLICIES = ("sextant", "gps_like", "directory", "sextant_sparse")
SCENARIOS = (
    "clear",
    "landmark_loss",
    "sparse_landmarks",
    "noisy_bearings",
    "gps_outage",
    "collinear",
    "fast_motion",
)

TICKS = 200
DT = 1.0
FIX_INTERVAL = 10
GPS_SIGMA_M = 2.0
HEADING_SIGMA_DEG = 2.0
SPEED_SIGMA_FRAC = 0.05
OUTAGE = (60, 160)  # tick window [start, end) for gps_outage

# Eight charted landmarks around a 1000 m x 1000 m operating area.
_RING = [
    Landmark("north", 500.0, 980.0),
    Landmark("north-east", 950.0, 900.0),
    Landmark("east", 980.0, 500.0),
    Landmark("south-east", 900.0, 80.0),
    Landmark("south", 500.0, 20.0),
    Landmark("south-west", 80.0, 100.0),
    Landmark("west", 20.0, 500.0),
    Landmark("north-west", 100.0, 920.0),
]
# Landmarks clustered near one distant shoreline: bearings all point
# roughly the same way, so lines of position cross at shallow angles
# and geometry is poor (dilution of precision).
_COLLINEAR = [
    Landmark(f"shore-{i}", 420.0 + 23.0 * i, 960.0 + (6.0 if i % 2 else -6.0))
    for i in range(8)
]


class _TraceRng:
    """An rng-shaped replay of pre-generated Gaussian draws.

    ``gauss(mu, sigma)`` returns ``mu + sigma * z`` for the next
    pre-generated standard-normal ``z``, so policies that consume the
    same trace see identical noise.
    """

    def __init__(self, z_values):
        self._z = iter(z_values)

    def gauss(self, mu, sigma):
        return mu + sigma * next(self._z)


def _scenario_params(name):
    params = {
        "landmarks": list(_RING),
        "bearing_sigma_deg": 0.5,
        "speed": 5.0,
        "outage": None,
        "landmark_loss": False,
    }
    if name == "clear":
        pass
    elif name == "landmark_loss":
        params["landmark_loss"] = True
    elif name == "sparse_landmarks":
        params["landmarks"] = [_RING[i] for i in (0, 2, 4)]
    elif name == "noisy_bearings":
        params["bearing_sigma_deg"] = 3.0
    elif name == "gps_outage":
        params["outage"] = OUTAGE
    elif name == "collinear":
        params["landmarks"] = list(_COLLINEAR)
    elif name == "fast_motion":
        params["speed"] = 15.0
    else:
        raise ValueError(f"unknown scenario: {name!r}")
    return params


def _visible_landmarks(params, tick, sparse):
    landmarks = params["landmarks"]
    if params["landmark_loss"]:
        # Landmarks drop out over time: 8 -> 1 by the final quarter,
        # so late fixes honestly fail for lack of sights.
        keep = max(1, len(landmarks) - (tick * len(landmarks)) // TICKS)
        landmarks = landmarks[:keep]
    if sparse:
        landmarks = landmarks[::2]
    return landmarks


def _truth_trace(seed, speed):
    """Seeded waypoint course: positions and per-tick headings."""
    rng = random.Random(f"sextant-truth-{seed}")
    x, y = 500.0, 500.0
    waypoint = (rng.uniform(120.0, 880.0), rng.uniform(120.0, 880.0))
    positions, headings = [], []
    for _ in range(TICKS):
        dx, dy = waypoint[0] - x, waypoint[1] - y
        dist = math.hypot(dx, dy)
        if dist < speed * DT:
            waypoint = (rng.uniform(120.0, 880.0), rng.uniform(120.0, 880.0))
            dx, dy = waypoint[0] - x, waypoint[1] - y
            dist = math.hypot(dx, dy) or 1.0
        heading = math.degrees(math.atan2(dy, dx))
        positions.append((x, y))
        headings.append(heading)
        x += speed * DT * dx / dist
        y += speed * DT * dy / dist
    return positions, headings


def _noise_trace(seed, scenario, landmark_names):
    """All noise for one run, pre-generated so policies share it.

    Heading/speed errors are mostly a per-run systematic bias
    (compass deviation, current, log miscalibration) plus a white
    component: purely white per-tick noise would make dead reckoning
    random-walk unrealistically slowly instead of drifting.
    """
    rng = random.Random(f"sextant-noise-{seed}-{scenario}")
    bias_weight = 0.85
    white_weight = math.sqrt(1.0 - bias_weight**2)
    heading_bias = rng.gauss(0.0, 1.0)
    speed_bias = rng.gauss(0.0, 1.0)
    return {
        # bearing z per tick per landmark
        "bearing": [
            {name: rng.gauss(0.0, 1.0) for name in landmark_names}
            for _ in range(TICKS)
        ],
        "heading": [
            bias_weight * heading_bias + white_weight * rng.gauss(0.0, 1.0)
            for _ in range(TICKS)
        ],
        "speed": [
            bias_weight * speed_bias + white_weight * rng.gauss(0.0, 1.0)
            for _ in range(TICKS)
        ],
        "gps": [(rng.gauss(0.0, 1.0), rng.gauss(0.0, 1.0)) for _ in range(TICKS)],
    }


def _run_policy(policy, params, positions, headings, noise):
    """Run one policy; return raw per-tick errors and fix tallies."""
    speed = params["speed"]
    outage = params["outage"]
    sparse = policy == "sextant_sparse"
    interval = FIX_INTERVAL * 2 if sparse else FIX_INTERVAL

    dr = DeadReckoner(positions[0][0], positions[0][1], sigma0=5.0)
    estimate = positions[0]  # directory's last-known position
    errors = []
    attempts = fixes = 0
    ellipse_hits = ellipse_total = 0
    ellipse_majors = []

    for tick in range(TICKS):
        truth = positions[tick]
        in_outage = outage is not None and outage[0] <= tick < outage[1]

        if policy in ("sextant", "sextant_sparse"):
            if tick % interval == 0:
                attempts += 1
                visible = _visible_landmarks(params, tick, sparse)
                z = [noise["bearing"][tick][lm.name] for lm in visible]
                sights = take_sights(
                    truth, visible, params["bearing_sigma_deg"], _TraceRng(z)
                )
                result = fix(sights)
                if result is not None:
                    fixes += 1
                    dr.apply_fix(result)
                    ellipse_total += 1
                    ellipse_majors.append(result.ellipse_major)
                    if result.contains(truth[0], truth[1]):
                        ellipse_hits += 1
            estimate = dr.pos
        elif policy == "gps_like":
            attempts += 1
            if not in_outage:
                fixes += 1
                zx, zy = noise["gps"][tick]
                estimate = (truth[0] + GPS_SIGMA_M * zx,
                            truth[1] + GPS_SIGMA_M * zy)
                dr.x, dr.y = estimate
                dr.sigma = GPS_SIGMA_M
                dr.distance_since_fix = 0.0
                ellipse_majors.append(ELLIPSE_SCALE_95 * GPS_SIGMA_M)
            else:
                estimate = dr.pos
        elif policy == "directory":
            attempts += 1
            if not in_outage:
                fixes += 1
                estimate = truth  # exact lookup
                ellipse_majors.append(0.0)
            # unreachable: hold stale last-known position, no DR
        else:  # pragma: no cover - guarded by POLICIES
            raise ValueError(f"unknown policy: {policy!r}")

        errors.append(math.hypot(estimate[0] - truth[0],
                                 estimate[1] - truth[1]))

        if tick + 1 < TICKS and policy != "directory":
            dr.step(
                headings[tick], speed, DT,
                HEADING_SIGMA_DEG, SPEED_SIGMA_FRAC,
                _TraceRng([noise["heading"][tick], noise["speed"][tick]]),
            )

    return {
        "errors": errors,
        "attempts": attempts,
        "fixes": fixes,
        "ellipse_hits": ellipse_hits,
        "ellipse_total": ellipse_total,
        "ellipse_majors": ellipse_majors,
    }


def _metrics(runs):
    errors = sorted(e for run in runs for e in run["errors"])
    n = len(errors)
    attempts = sum(run["attempts"] for run in runs)
    fixes = sum(run["fixes"] for run in runs)
    ellipse_total = sum(run["ellipse_total"] for run in runs)
    ellipse_hits = sum(run["ellipse_hits"] for run in runs)
    majors = [m for run in runs for m in run["ellipse_majors"]]
    return {
        "rms_error": math.sqrt(sum(e * e for e in errors) / n),
        "p95_error": errors[max(0, math.ceil(0.95 * n) - 1)],
        "max_error": errors[-1],
        "fix_success_rate": (fixes / attempts) if attempts else 0.0,
        # Only sextant policies report ellipse coverage (contract).
        "ellipse_coverage": (ellipse_hits / ellipse_total)
        if ellipse_total else None,
        "mean_ellipse_major": (sum(majors) / len(majors)) if majors else None,
        "ticks": n,
        "fix_attempts": attempts,
        "fixes": fixes,
    }


def run_benchmark(seeds=range(5), scenarios=SCENARIOS, policies=POLICIES):
    """Run all policies over all scenarios on identical seeded traces.

    ``seeds`` is an iterable of seeds (or an int N for range(N)).
    Returns a JSON-serialisable dict of per-scenario, per-policy
    metrics: rms_error, p95_error, max_error (metres),
    fix_success_rate, ellipse_coverage (sextant policies; None
    otherwise / when no fix succeeded), mean_ellipse_major (metres),
    plus tick/fix counts for conservation checks.
    """
    if isinstance(seeds, int):
        seeds = range(seeds)
    seeds = list(seeds)
    results = {}
    for scenario in scenarios:
        params = _scenario_params(scenario)
        names = [lm.name for lm in params["landmarks"]]
        per_policy = {policy: [] for policy in policies}
        for seed in seeds:
            positions, headings = _truth_trace(seed, params["speed"])
            noise = _noise_trace(seed, scenario, names)
            for policy in policies:
                per_policy[policy].append(
                    _run_policy(policy, params, positions, headings, noise)
                )
        results[scenario] = {
            "policies": {
                policy: _metrics(per_policy[policy]) for policy in policies
            }
        }
    return {
        "simulation": True,
        "seeds": seeds,
        "ticks_per_run": TICKS,
        "dt": DT,
        "fix_interval": FIX_INTERVAL,
        "gps_sigma_m": GPS_SIGMA_M,
        "bearing_sigma_note": "per-scenario; see SPEC",
        "policies": list(policies),
        "scenarios": results,
    }
