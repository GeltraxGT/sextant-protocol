# CONTRACT — Sextant Protocol (binding)

Position fixing from angles to landmarks, dead reckoning between
fixes, error ellipses: localisation without GPS. A sextant sight
gives a line of position; crossing lines give a fix; between fixes
you dead-reckon and uncertainty grows until the next sight.

Python 3.10+ stdlib only. Deterministic per seed. Simulation,
labelled everywhere. GeltraxGT only. No credentials, no backdating.
Owner confirmation (2026-12-13): "I confirm you may go ahead in all
ten crazy-slate-10 clones despite the execution-risk check: write
and run code, PRs, merge, benchmarks, deploy Pages"

## Slice A — core + simulation (`sextant/core.py`, `sextant/sim.py`, `sextant/__init__.py`, `tests/test_core.py`)
- `Landmark(name, x, y)` dataclass; `Sight(landmark, bearing_deg,
  sigma_deg)` — bearing measured from the observer toward the
  landmark, degrees, 0 = +x axis, counter-clockwise.
- `take_sights(true_pos, landmarks, sigma_deg, rng, visible=None)`
  -> list[Sight] with Gaussian bearing noise (seeded rng).
- `fix(sights) -> Fix | None`: weighted least-squares intersection
  of lines of position (normal equations). `Fix(x, y, cov_xx,
  cov_xy, cov_yy, ellipse_major, ellipse_minor, ellipse_angle_deg,
  n_sights, residual_rms_deg)`. Covariance from the weighted
  Jacobian; error ellipse = 95% region (scale factor stated).
  Return None (honest no-fix) for <2 sights or singular geometry
  (collinear landmarks / parallel lines) — never fabricate.
- `DeadReckoner(x, y, sigma0)`: `step(heading_deg, speed, dt,
  heading_sigma_deg, speed_sigma_frac, rng)` advances estimated
  position with noisy heading/speed applied to the estimate while
  caller advances truth separately; uncertainty `sigma` grows with
  distance travelled and time; `apply_fix(fix)` resets estimate to
  fix and sigma from ellipse. Track `distance_since_fix`.
- `sim.run_benchmark(seeds=...) -> dict`: a vessel moves on a
  seeded course (waypoints, constant speed) for T ticks. Policies
  on identical seeded truth/noise traces:
  - `sextant`: sight fix every K ticks from visible landmarks +
    dead reckoning between.
  - `gps_like`: precise fix (small sigma) every tick, except
    during outage windows where it dead-reckons with no fixes.
  - `directory`: exact position lookup every tick when the
    directory is reachable; unreachable = no fix at all and stale
    last-known position held (no dead reckoning).
  - `sextant_sparse`: sextant with half the landmarks / longer
    fix interval (ablation).
  Scenarios: `clear`, `landmark_loss` (landmarks drop out over
  time), `sparse_landmarks`, `noisy_bearings`, `gps_outage`
  (long outage window), `collinear` (landmarks near one line:
  poor geometry), `fast_motion`.
  Metrics per policy: rms_error, p95_error, max_error,
  fix_success_rate, ellipse_coverage (fraction of fixes whose 95%
  ellipse contains truth; sextant policies), mean_ellipse_major.
  Honest expectation: GPS-like wins whenever it has signal;
  sextant wins outage; collinear geometry inflates ellipses or
  fails; dead reckoning drifts. Publish whatever numbers say.
- Tests: exact fix recovery with zero noise (>=3 landmarks),
  two-sight fix, <2 sights -> None, collinear -> None or huge
  ellipse (assert whichever contract behaviour implemented:
  singular -> None), noisy fix near truth, ellipse contains truth
  at roughly stated rate over many seeds (loose bounds), DR sigma
  grows, apply_fix resets, determinism, benchmark shape + all
  policies/scenarios present, conservation of ticks.

## Slice B — SPEC + bench + CLI (`SPEC.md`, `bench/bench.py`, `bin/sextant`, `tests/test_bench_cli.py`)
- RFC-style SPEC (explicitly not IETF): sight model, lines of
  position, least-squares fix, error ellipse maths, dead-reckoning
  error growth, fix cadence, landmark geometry (dilution of
  precision), comparison vs GPS/directory, security/abuse (false
  landmarks = spoofed beacons, bearing spoofing, landmark survey
  error, chart poisoning), honest limits (2-D flat world, known
  landmark positions assumed, no refraction/clock/altitude).
- `bench/bench.py`: imports core, runs `sim.run_benchmark`,
  writes `bench/results.json`; core absent -> exit 2, write
  nothing (never fabricate). Do not commit results.json in slice
  PR if core not merged; integration generates it.
- `bin/sextant demo|bench|sim` exit 0 ok / 2 usage-or-missing-
  core / 1 error. Executable bit.
- Tests pass without core (skip/refusal) and with it.

## Slice C — demo (`web/index.html`, `web/sextant.js`, inline CSS ok, `tests/test_demo.py`)
- Self-contained, zero external resources. Canvas chart: landmarks,
  vessel true track vs estimated track, sight lines at fix moments,
  error ellipse drawn, dead-reckoning drift between fixes.
  Controls: policy toggle (sextant/gps/directory), scenario
  (clear/landmark loss/outage/collinear), fix-interval slider,
  bearing-noise slider. Counters in words: RMS error, fixes,
  ellipse size, status (fix / dead reckoning / no fix).
- Labelled in-browser simulation, loading state, keyboard +
  reduced-motion, status in words not colour alone.
- JS mirrors core rules at smaller scale; not byte-identical.
- Tests: files exist, no external URLs, required labels/controls.

## Integration (coordinator)
Merge PRs only after green CI (3.10+3.12). Real benchmark ->
bench/results.json, screenshots/GIF headless Chromium, full README
with honest losses, exec-bit fix if API push drops it, fresh-clone
verification, Pages 200.
