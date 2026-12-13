# Sextant Protocol

Position fixing from angles to landmarks, dead reckoning between
fixes, and error ellipses — localisation without GPS. A sight gives
a line of position; crossing lines give a fix; between fixes you
dead-reckon and uncertainty grows until the next sight.

> **Simulation / research toy.** 2-D flat world, landmark positions
> assumed known exactly, invented noise constants. Not navigation
> software. See [SPEC.md](SPEC.md) for the full model and limits.

**Live demo:** https://geltraxgt.github.io/sextant-protocol/

![Demo](docs/screenshots/demo.png)
![Sights and dead reckoning](docs/screenshots/sights.gif)
![Collinear landmarks](docs/screenshots/collinear.png)

## How it works

- **Sight**: bearing from observer to a known landmark, Gaussian
  noise. Each sight is a line of position with range-proportional
  fuzz.
- **Fix**: weighted least-squares intersection of the lines
  (Gauss–Newton on the bearing model), covariance from the
  weighted Jacobian, reported as a 95% error ellipse. Fewer than
  two sights or singular geometry returns an honest **no-fix** —
  a position is never fabricated.
- **Dead reckoning**: heading/speed steps with systematic bias, so
  the estimate drifts between fixes; sigma grows with distance and
  time, and resets from the ellipse at each fix.
- **Baselines**: `gps_like` (precise fix every tick, dead-reckons
  through outages), `directory` (exact lookup, stale hold with no
  dead reckoning when unreachable), `sextant_sparse` (ablation:
  fewer landmarks, longer fix interval).

## Benchmark (real run, `bench/results.json`)

10 seeds × 200 ticks, identical seeded truth/noise per policy.
RMS error in metres:

| scenario | sextant | gps_like | directory | sextant_sparse |
|---|---:|---:|---:|---:|
| clear | 3.17 | **2.75** | **0.00** | 5.06 |
| gps_outage | **3.34** | 8.82 | 136.33 | 5.75 |
| landmark_loss | 7.73 | **2.80** | **0.00** | 7.93 |
| sparse_landmarks | 5.79 | **2.80** | **0.00** | 41.96 |
| noisy_bearings | 17.83 | **2.86** | **0.00** | 26.32 |
| collinear | 20.55 | **2.80** | **0.00** | 28.29 |
| fast_motion | 4.21 | **2.80** | **0.00** | 7.06 |

Honest reading:

- **GPS-like wins whenever it has signal, and the directory is
  exact whenever reachable.** Sextant's whole case is the outage:
  RMS 3.34 m while GPS dead-reckons to 8.82 and the directory's
  stale hold collapses to 136 m (max 385 m). Infrastructure-free
  fixing is insurance, not a replacement.
- **Geometry is destiny.** Collinear landmarks: RMS 20.55 m and a
  45.7 m mean ellipse major axis — the ellipse honestly warns you.
  Sparse ablation with two near-opposite landmarks is worse
  (41.96 m, ellipse 143.9 m). Dilution of precision is not a
  footnote; it is the error budget.
- **The ellipse is calibrated, roughly.** 95% ellipse coverage
  across scenarios: 0.90–0.98. It contains the truth about as
  often as it claims — in this model, with exact landmark charts.
  Survey error (SPEC) breaks that.
- **Landmark loss degrades gracefully, then stops.** Fix rate
  0.90 as landmarks drop out; below two sights it reports no-fix
  instead of guessing.
- Bearing noise is brutal: noisy_bearings RMS 17.83 m. Angle-only
  fixing pays range × sigma on every sight.

## Run it

```sh
./bin/sextant demo    # one seeded fix, printed in words
./bin/sextant bench   # writes bench/results.json
./bin/sextant sim     # benchmark JSON to stdout
python3 -m unittest discover -s tests -v
```

Python 3.10+ standard library only.

## Honest limits

Simulation with invented constants; no refraction, clock error,
altitude, Earth curvature, or real sensor model. Landmark
positions are assumed surveyed perfectly — false landmarks and
chart poisoning are discussed in SPEC.md, not defended. The demo
mirrors the core rules in JavaScript at smaller scale; it is not
byte-identical, and benchmark numbers come from the Python core.

## Future work

Range+bearing sights, landmark survey-error modelling, fix
scheduling by ellipse growth, multi-observer cooperative fixes,
second implementation against SPEC.md.

MIT licensed. Crazy slate 10, GeltraxGT.
