# Sextant Protocol — Specification

```
Category:  Experimental (research toy / simulation)
Status:    This document is written in an RFC-like style for clarity.
           It is NOT an IETF RFC, was not produced by the IETF, and
           carries no IETF, standards-track, or interoperability status.
```

## Abstract

The Sextant Protocol fixes a position from measured **bearings**
(angles) to landmarks whose positions are assumed known, dead-reckons
between fixes, and reports an **error ellipse** with every fix so the
consumer knows how much to trust it. It is localisation without GPS
and without a directory lookup: a sextant sight gives a *line of
position* (LOP); crossing lines give a fix; between fixes uncertainty
grows until the next sight.

This is a **simulation / research toy**. Every number it produces is
simulated, in a flat two-dimensional world, and is labelled as such.
Nothing here is navigation equipment and nothing here should be used
to navigate anything real.

The key words MUST, MUST NOT, SHOULD, SHOULD NOT, and MAY in this
document are to be interpreted as in RFC 2119 style — as requirements
on an implementation of *this toy* — without implying any IETF process
or endorsement.

## 1. Terminology

- **Landmark**: a charted point `Landmark(name, x, y)` whose position
  is assumed known exactly (see §10 for what breaks when it is not).
- **Sight**: one bearing measurement `Sight(landmark, bearing_deg,
  sigma_deg)`. The bearing is measured **from the observer toward the
  landmark**, in degrees, with `0°` along the `+x` axis and angles
  increasing counter-clockwise. `sigma_deg` is the 1-sigma standard
  deviation of the bearing error, in degrees.
- **Line of position (LOP)**: the set of observer positions consistent
  with one sight — a straight line through the landmark.
- **Fix**: a position estimate `Fix(x, y, cov_xx, cov_xy, cov_yy,
  ellipse_major, ellipse_minor, ellipse_angle_deg, n_sights,
  residual_rms_deg)` obtained by combining two or more LOPs, together
  with its covariance and 95% error ellipse. A fix MAY be absent:
  "no fix" is an honest, first-class result (§5.4).
- **Dead reckoning (DR)**: advancing an estimated position by heading
  and speed between fixes, with growing uncertainty (§7).
- **Chart**: the set of landmark positions an observer trusts. The
  chart is an input, not something this protocol verifies (§10).

Units are abstract: positions in "world units", time in ticks,
speed in units per tick. Angles are degrees at the API surface and
radians internally.

## 2. Sight model

For an observer at true position `p = (x, y)` and a landmark at
`L = (lx, ly)`, the true bearing is

```
theta_true = atan2(ly - y, lx - x)
```

A sight reports

```
theta = theta_true + epsilon,    epsilon ~ Normal(0, sigma_deg)
```

with independent Gaussian noise per sight, drawn from a seeded RNG so
runs are deterministic per seed. `take_sights(true_pos, landmarks,
sigma_deg, rng, visible=None)` returns one `Sight` per visible
landmark. Visibility is an input (range, occlusion, weather are the
caller's problem); the model has no refraction, no dip of the horizon,
no clock error, and no altitude — a bearing is the whole measurement.

Two consequences of the model are worth stating plainly:

1. **A bearing carries no range.** One sight says "somewhere on this
   line", nothing more. Range information only enters through the
   crossing geometry of several sights (or through a DR prior).
2. **Angular noise becomes positional noise proportional to range.**
   A bearing error of `sigma` radians displaces the LOP sideways by
   approximately `range * sigma` at the observer. A landmark ten times
   farther away contributes a line ten times fuzzier, for the same
   instrument. This is why the fix in §5 is *weighted*.

## 3. Lines of position

A sight with bearing `theta` to landmark `L` defines the LOP

```
p = L - r * u,   r > 0,   u = (cos theta, sin theta)
```

i.e. the observer lies on the ray that ends at the landmark from the
direction opposite the bearing. With the unit normal
`n = (-sin theta, cos theta)`, the same line is

```
n . (p - L) = 0        <=>        n . p = n . L
```

For a candidate position `p`, the signed perpendicular distance from
`p` to the LOP is `n . (p - L)`, and the equivalent angular residual
is approximately

```
residual_rad  ~=  n . (p - L) / range(p, L)
```

(small-angle approximation; exact for the linearised problem the fix
solves). Each sight therefore contributes one linear equation in the
unknown `p`, with noise standard deviation `range * sigma_rad` in
perpendicular-distance units. Two non-parallel LOPs intersect at a
point; three or more generally do not concur, and the disagreement —
the residuals — is information, not embarrassment (§5.3, §10).

## 4. Overview of operation

An observer following this protocol repeats:

1. **Sight**: measure bearings to every visible landmark.
2. **Fix**: combine the LOPs into a weighted least-squares fix with a
   covariance and error ellipse (§5), or report no fix.
3. **Dead-reckon**: between fixes, advance the estimate by heading and
   speed; uncertainty grows with distance and time (§7).
4. **Reset on fix**: a successful fix replaces the DR estimate and
   resets its uncertainty from the fix ellipse.

The fix cadence (every `K` ticks) is a policy choice trading sight
effort against DR drift; §8 discusses it. The benchmark (§9) compares
this loop against GPS-like and directory policies on identical seeded
truth and noise traces.

## 5. The least-squares fix

### 5.1 Formulation

Given sights `i = 1..m` with normals `n_i`, landmarks `L_i`, ranges
`r_i` (estimated from the DR prior or iterated from the current
solution), and bearing sigmas `sigma_i` (radians), define the
perpendicular-distance noise `s_i = r_i * sigma_i`. The fix is the
weighted least-squares solution of

```
minimise over p:   sum_i  ( n_i . p - n_i . L_i )^2 / s_i^2
```

With Jacobian rows `J_i = n_i^T / s_i` and `b_i = (n_i . L_i) / s_i`,
the normal equations are

```
(J^T J) p = J^T b
```

a 2x2 system. Implementations MUST weight by `1 / s_i^2` (equivalently
`1 / (r_i sigma_i)^2`): an unweighted intersection lets the farthest,
fuzziest landmark dominate the answer, which is precisely backwards.

### 5.2 Covariance and the error ellipse

Under the Gaussian model of §2, the covariance of the estimate is

```
Cov(p) = (J^T J)^-1  =  [[cov_xx, cov_xy], [cov_xy, cov_yy]]
```

The **error ellipse** is the 95% confidence region
`{ p : (p - p_hat)^T Cov^-1 (p - p_hat) <= chi2_2(0.95) }`, where
`chi2_2(0.95) = 5.991`, so the scale factor is `sqrt(5.991) ~= 2.448`.
With eigenvalues `lambda_max >= lambda_min` of `Cov`:

```
ellipse_major = 2.448 * sqrt(lambda_max)     (semi-major axis)
ellipse_minor = 2.448 * sqrt(lambda_min)     (semi-minor axis)
ellipse_angle_deg = 0.5 * atan2(2 cov_xy, cov_xx - cov_yy)
```

(the angle of the major axis, degrees, same convention as bearings).
An implementation MUST state its scale factor wherever it reports an
ellipse; an ellipse without a stated coverage level is decoration.
Under the model, the true position falls inside the 95% ellipse in
about 95% of fixes — the benchmark measures this as
`ellipse_coverage`, and a large deviation from 0.95 means the noise
model, the weighting, or the chart is wrong (§10), not that the
ellipse needs cosmetic resizing.

### 5.3 Residuals

`residual_rms_deg` is the root-mean-square angular residual of the
sights at the fitted position. With exactly two sights the residuals
are zero by construction and carry no diagnostic value. With three or
more, a large residual RMS relative to `sigma_deg` indicates a bad
sight, a misidentified landmark, or a wrong chart entry, and SHOULD be
surfaced to the consumer rather than silently absorbed (§10).

### 5.4 Honest no-fix

`fix(sights)` MUST return `None` — never a fabricated position — when:

- fewer than two sights are available, or
- the geometry is singular: `J^T J` is (near-)singular because the
  LOPs are parallel or near-parallel, e.g. all visible landmarks are
  collinear with the observer or clustered in one direction.

Near-singular geometry that still solves produces a very elongated
ellipse; that elongation is the honest answer and MUST NOT be clipped
to look respectable. Consumers MUST handle `None` by continuing to
dead-reckon (with growing sigma), not by reusing a stale fix as if it
were fresh.

## 6. Landmark geometry and dilution of precision

Fix quality is governed by geometry as much as by instrument noise —
the same dilution-of-precision (DOP) phenomenon as in satellite
navigation, with landmarks in place of satellites.

- For two LOPs crossing at angle `phi`, positional error along the
  bisector scales like `s / sin(phi)`. A 90° crossing is optimal;
  at `phi = 10°` the error is already ~5.8x larger; as `phi -> 0`
  (collinear landmarks) it diverges, which is the singular case of
  §5.4.
- In general, `trace(Cov)` (equivalently
  `ellipse_major^2 + ellipse_minor^2`, up to the scale factor) is the
  scalar summary: it grows when landmarks are far (large `s_i`), when
  they are angularly clustered as seen by the observer, and when few
  are visible. A useful mental model: the observer wants landmarks
  **near, numerous, and spread around the horizon**.
- Adding a landmark never hurts the *modelled* covariance, but a
  landmark with a wrong charted position hurts the *actual* fix
  (§10) — geometry cannot rescue a poisoned chart.
- The `collinear` benchmark scenario exists to demonstrate this:
  landmarks near one line produce inflated ellipses or no fix at all,
  and the honest outcome is to publish that, not to tune it away.

Implementations SHOULD expose ellipse size (or trace of covariance)
alongside every fix so a consumer can gate on it: e.g. accept the fix
only if `ellipse_major` is below a mission threshold, else keep
dead-reckoning and sight again.

## 7. Dead reckoning and error growth

Between fixes, `DeadReckoner(x, y, sigma0)` advances the estimate by
commanded heading and speed:

```
step(heading_deg, speed, dt, heading_sigma_deg, speed_sigma_frac, rng)
```

The estimate is advanced with **noisy** heading and speed (Gaussian
perturbations drawn from the seeded RNG); the caller advances the true
position separately with the true motion. The reckoner tracks
`distance_since_fix` and a scalar uncertainty `sigma`.

Error growth, to first order, over distance `d` travelled since the
last fix:

- **Cross-track** error from heading noise: `~ d * sigma_heading_rad`
  for a persistent heading bias; for independent per-step heading
  noise it accumulates as a random walk, `~ sqrt(sum (step * sigma_h)^2)`.
- **Along-track** error from speed error: `~ d * speed_sigma_frac`
  for a persistent speed bias; random-walk growth for independent
  per-step noise.
- Either way, `sigma` grows monotonically with distance and time,
  roughly

  ```
  sigma(d) ~= sqrt( sigma0^2 + (d * sigma_heading_rad)^2
                              + (d * speed_sigma_frac)^2 )
  ```

  as a conservative (bias-like) envelope. The exact update is an
  implementation choice; monotonic growth and honest magnitude are
  not. A DR sigma that stays flat while the vessel moves is a lie.

`apply_fix(fix)` resets the estimate to the fix position, resets
`sigma` from the fix ellipse (e.g. from `ellipse_major` divided by
the 95% scale factor), and zeroes `distance_since_fix`. This reset is
the whole point of the protocol: DR error is unbounded over time, and
only an external observation — a sight fix, a GPS fix, a directory
answer — bounds it again.

A subtlety: DR noise here models *estimation* error (the navigator's
heading/speed knowledge is imperfect), not the vessel wandering off
course. The truth trace is whatever the caller sails; the estimate
drifts away from it.

## 8. Fix cadence

Sighting every tick minimises error and maximises effort; sighting
rarely lets DR drift dominate. The error budget over one interval of
`K` ticks at speed `v` is roughly

```
error ~= sqrt( fix_error^2 + (K * v * sigma_heading_rad)^2
                            + (K * v * speed_sigma_frac)^2 )
```

so the useful cadence is set by how fast DR growth overtakes fix
error: once `K * v * sigma_heading_rad >> ellipse_major / 2.448`,
more frequent sights help; before that, they mostly re-measure the
same uncertainty. The `sextant_sparse` benchmark policy (half the
landmarks, longer fix interval) is the ablation that prices cadence
and landmark density. Fast motion (`fast_motion` scenario) tightens
the cadence requirement linearly in speed, because DR growth is per
unit distance, not per tick.

## 9. Comparison with GPS-like and directory localisation

The benchmark (`sim.run_benchmark`) sails a vessel on a seeded course
and scores four policies on identical truth/noise traces:

| Policy | Observation | Between observations | Failure mode |
|---|---|---|---|
| `sextant` | bearing fix every K ticks | dead reckoning | poor geometry, landmark loss, bearing noise |
| `gps_like` | precise fix (small sigma) every tick | dead reckoning during outage windows | outage: DR drift until signal returns |
| `directory` | exact position lookup every tick when reachable | **none** — stale last-known position held | unreachable: error grows at full vessel speed |
| `sextant_sparse` | sextant with half the landmarks / longer interval | dead reckoning | ablation: prices density and cadence |

Scenarios: `clear`, `landmark_loss` (landmarks drop out over time),
`sparse_landmarks`, `noisy_bearings`, `gps_outage` (long outage
window), `collinear` (poor geometry), `fast_motion`. Metrics per
policy: `rms_error`, `p95_error`, `max_error`, `fix_success_rate`,
`ellipse_coverage` and `mean_ellipse_major` (sextant policies).

Honest expectations, stated before looking at numbers:

- **GPS-like wins whenever it has signal.** A precise fix every tick
  beats angles to landmarks; that is why the real world uses GPS.
  Sextant's claim is only about the outage window, where it keeps
  bounding error while GPS dead-reckons.
- **Directory is exact or useless.** When reachable it has zero error;
  when not, holding a stale position is worse than dead reckoning,
  because the estimate does not even move with the vessel. It models
  any "ask the infrastructure where I am" scheme.
- **Sextant degrades gracefully but really degrades**: landmark loss,
  sparse charts, noisy bearings, and collinear geometry all inflate
  ellipses, drop fix success, or both. Graceful is not the same as
  good.
- Whatever the numbers say is what gets published, including losses.
  `bench/bench.py` writes them to `bench/results.json`; it MUST NOT
  fabricate results when the core is absent (exit 2, write nothing).

Conceptually: GPS is infrastructure in orbit, the directory is
infrastructure on the network, and the sextant is infrastructure on
the chart — passive landmarks and local computation. The sextant
needs no signal, no clock synchronisation, and no one to answer, at
the price of geometry-dependent accuracy and total dependence on the
chart being right.

## 10. Security and abuse considerations

This protocol trusts its chart completely and its bearings mostly.
Both trusts can be abused. In a real deployment these are the attacks;
in this toy they are documented so nobody mistakes the simulation for
a secure localisation scheme.

### 10.1 False landmarks (spoofed beacons)

An attacker who can plant or impersonate a landmark — a fake beacon
at a known-looking position, or a real landmark moved — injects a
sight whose LOP is systematically wrong. With exactly two sights the
fix is dragged with no residual trace. With three or more, the false
LOP disagrees with the honest ones and shows up in residuals.
Mitigations: require redundancy (SHOULD sight at least three, prefer
four or more landmarks), gate on residual RMS, and use robust
estimators or leave-one-out consistency checks (refit dropping each
sight; a sight whose removal collapses the residuals is suspect).
None of this helps if the attacker controls a majority of visible
landmarks consistently — then the "fix" is wherever they say it is.

### 10.2 Bearing spoofing

Anything that corrupts the measured angle — a decoy light the observer
mistakes for the landmark, signal-level spoofing if bearings are
derived from radio, or a compromised sensor — is equivalent to a
false landmark for that sight. A *consistent* spoof (all bearings
rotated by the same offset, e.g. a misaligned compass / heading
reference) is worse: LOPs still nearly concur, residuals stay small,
and the fix is rotated around the landmark field. Cross-checks
against DR (innovation gating: reject fixes implausibly far from the
DR estimate given its sigma, via Mahalanobis distance) catch jumps,
not slow consistent drift.

### 10.3 Landmark survey error

Charted positions are never exact. A survey error `delta_L` in a
landmark shifts its LOP by up to `|delta_L|` and biases every fix
that uses it, in the same direction, every time. Unlike bearing
noise, survey error does **not** average away over repeated fixes,
and it is not represented in the covariance of §5.2 — so ellipse
coverage falls below 95% while the ellipses look unchanged. Honest
deployments would carry per-landmark survey covariance into the
weighting (`s_i^2 = (r_i sigma_i)^2 + n_i^T Cov_Li n_i`); this toy
assumes exact charts and says so (§11).

### 10.4 Chart poisoning

The chart is code-adjacent data: whoever can edit it can move every
observer who trusts it, silently and at scale. A poisoned chart
entry is a false landmark (§10.1) with distribution. Mitigations are
the usual supply-chain ones, none implemented here: authenticated,
signed chart releases; versioning and rollback; diff review for
landmark moves; pinning chart versions per voyage; and treating
unexpected chart changes mid-voyage as hostile until explained.
Consumers SHOULD record which chart version produced a fix, so a
poisoned fix is at least attributable after the fact.

### 10.5 What the protocol does not defend

There is no authentication of sights, no encryption, no privacy
property (an observer who broadcasts its sights broadcasts its
position), and no defence against an attacker who controls the
observer's sensors or chart outright. Availability attacks — hiding
landmarks, jamming the view — degrade the protocol to pure dead
reckoning with unbounded drift; the honest response is a growing
sigma and a declared no-fix, never a confident stale position.

## 11. Honest limits

- **2-D flat world.** No sphere, no projection, no great circles.
  Bearings on a real chart need geodesy this toy does not do.
- **Known landmark positions assumed.** Survey error and chart
  poisoning (§10.3, §10.4) are out of model.
- **No refraction, clock, altitude, or dip.** A real sextant measures
  altitude of celestial bodies against a clock; this protocol borrows
  the name and the LOP idea, and measures horizontal bearings to
  landmarks instead. It is closer to coastal pilotage by compass
  bearings than to celestial navigation.
- **Gaussian, independent bearing noise.** Real errors are correlated
  (compass deviation, misidentification) and heavy-tailed. Coverage
  claims hold only under the stated model.
- **Visibility is given.** Weather, range limits, and occlusion are
  inputs, not modelled.
- **Simulation only.** Deterministic per seed, Python 3.10+ standard
  library only, labelled as simulation everywhere it appears. Results
  describe the toy's behaviour under its assumptions, not any real
  vessel, coast, or instrument.

## 12. Conformance summary

An implementation conforms to this specification if it:

1. uses the bearing convention of §1 and the sight model of §2;
2. computes fixes by range-weighted least squares over LOPs (§5.1),
   reports covariance and a 95% ellipse with stated scale factor
   (§5.2), and returns an honest no-fix for <2 sights or singular
   geometry (§5.4);
3. dead-reckons with monotonically growing uncertainty and resets on
   fix (§7);
4. labels all output as simulation, and never fabricates a fix, a
   benchmark result, or a coverage claim it did not measure.
