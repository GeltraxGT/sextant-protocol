"""Core maths for the Sextant Protocol (simulation / research toy).

Position fixing from bearings to known landmarks: each sight gives a
line of position through the landmark, crossing lines give a fix by
weighted least squares, and between fixes a dead reckoner advances the
estimate while its uncertainty grows.

Bearings are measured from the observer toward the landmark, in
degrees, 0 = +x axis, counter-clockwise.  Positions are metres in a
flat 2-D world.  Python standard library only; deterministic per seed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# 95% confidence region for a 2-D Gaussian: chi-square with 2 dof.
CHI2_95_2DOF = 5.991464547107979
ELLIPSE_SCALE_95 = math.sqrt(CHI2_95_2DOF)  # ~2.4477

# A fix whose information matrix is this ill-conditioned is treated as
# singular geometry: no honest fix exists, so ``fix`` returns None
# rather than fabricating a position.
_SINGULAR_RATIO = 1e-10
# Floor for a stated bearing sigma so zero-noise sights stay finite.
_MIN_SIGMA_DEG = 1e-6


@dataclass(frozen=True)
class Landmark:
    name: str
    x: float
    y: float


@dataclass(frozen=True)
class Sight:
    landmark: Landmark
    bearing_deg: float
    sigma_deg: float


@dataclass(frozen=True)
class Fix:
    x: float
    y: float
    cov_xx: float
    cov_xy: float
    cov_yy: float
    ellipse_major: float  # 95% semi-major axis, metres
    ellipse_minor: float  # 95% semi-minor axis, metres
    ellipse_angle_deg: float  # direction of the major axis, degrees
    n_sights: int
    residual_rms_deg: float

    def contains(self, x: float, y: float) -> bool:
        """True if (x, y) lies inside this fix's 95% error ellipse."""
        det = self.cov_xx * self.cov_yy - self.cov_xy * self.cov_xy
        if det <= 0.0:
            return False
        dx, dy = x - self.x, y - self.y
        maha2 = (
            self.cov_yy * dx * dx
            - 2.0 * self.cov_xy * dx * dy
            + self.cov_xx * dy * dy
        ) / det
        return maha2 <= CHI2_95_2DOF


def _wrap_deg(angle: float) -> float:
    """Wrap an angle difference to (-180, 180]."""
    wrapped = (angle + 180.0) % 360.0 - 180.0
    return 180.0 if wrapped == -180.0 else wrapped


def true_bearing_deg(true_pos, landmark: Landmark) -> float:
    """Exact bearing from ``true_pos`` toward ``landmark``."""
    return math.degrees(
        math.atan2(landmark.y - true_pos[1], landmark.x - true_pos[0])
    )


def take_sights(true_pos, landmarks, sigma_deg, rng, visible=None):
    """Take noisy bearing sights from ``true_pos`` to ``landmarks``.

    ``visible`` optionally restricts which landmarks can be seen: an
    iterable of landmark names and/or ``Landmark`` objects.  Bearing
    noise is Gaussian with standard deviation ``sigma_deg``, drawn
    from the seeded ``rng`` (anything with a ``gauss`` method).
    """
    if visible is None:
        seen = list(landmarks)
    else:
        visible = list(visible)
        names = {v for v in visible if isinstance(v, str)}
        objects = {id(v) for v in visible if not isinstance(v, str)}
        seen = [lm for lm in landmarks if lm.name in names or id(lm) in objects]
    sights = []
    for lm in seen:
        noise = rng.gauss(0.0, sigma_deg) if sigma_deg > 0 else 0.0
        sights.append(
            Sight(
                landmark=lm,
                bearing_deg=_wrap_deg(true_bearing_deg(true_pos, lm) + noise),
                sigma_deg=sigma_deg,
            )
        )
    return sights


def _solve_2x2(a, b, c, d, e, f):
    """Solve symmetric [[a, b], [b, d]] @ [x, y] = [e, f].

    Returns None for singular geometry, judged by the eigenvalue
    ratio (a plain determinant check is fooled by sin(180 deg) being
    1e-16 rather than 0, which would fabricate a position along a
    collinear line of landmarks).
    """
    trace = a + d
    disc = math.sqrt(max(0.0, (a - d) ** 2 + 4.0 * b * b))
    lam_max = (trace + disc) / 2.0
    lam_min = (trace - disc) / 2.0
    if lam_max <= 0.0 or lam_min <= _SINGULAR_RATIO * lam_max:
        return None
    det = a * d - b * c
    return ((e * d - b * f) / det, (a * f - e * c) / det)


def _initial_guess(sights):
    """Unweighted intersection of the lines of position.

    Each sight's line passes through its landmark with direction
    (cos bearing, sin bearing); its normal is (-sin, cos), giving the
    constraint n . p = n . landmark.  Returns None when the lines are
    (near-)parallel, e.g. collinear landmarks sighted along their line.
    """
    a = b = d = e = f = 0.0
    for s in sights:
        theta = math.radians(s.bearing_deg)
        nx, ny = -math.sin(theta), math.cos(theta)
        rhs = nx * s.landmark.x + ny * s.landmark.y
        a += nx * nx
        b += nx * ny
        d += ny * ny
        e += nx * rhs
        f += ny * rhs
    return _solve_2x2(a, b, b, d, e, f)


def fix(sights):
    """Weighted least-squares fix from bearing sights, or None.

    Gauss-Newton on the bearing model theta_i(p) with weights
    1/sigma_i^2, seeded by the line-of-position intersection.
    Covariance is inv(J^T W J) at the solution; the error ellipse is
    the 95% region (semi-axes scaled by sqrt(chi2_2,0.95) ~= 2.4477).

    Returns None -- an honest no-fix -- for fewer than two sights or
    singular geometry (parallel lines / collinear landmarks sighted
    along their line).  A position is never fabricated.
    """
    sights = list(sights)
    if len(sights) < 2:
        return None
    guess = _initial_guess(sights)
    if guess is None:
        return None
    px, py = guess

    cov = None
    for _ in range(50):
        # Build normal equations A @ delta = g for the bearing model.
        a = b = d = g0 = g1 = 0.0
        for s in sights:
            dx, dy = s.landmark.x - px, s.landmark.y - py
            r2 = dx * dx + dy * dy
            if r2 == 0.0:
                return None  # observer on top of a landmark: no bearing
            sigma_rad = math.radians(max(s.sigma_deg, _MIN_SIGMA_DEG))
            w = 1.0 / (sigma_rad * sigma_rad)
            # d(theta)/dp = (dy, -dx) / r^2
            jx, jy = dy / r2, -dx / r2
            model_deg = math.degrees(math.atan2(dy, dx))
            resid_rad = math.radians(_wrap_deg(s.bearing_deg - model_deg))
            a += w * jx * jx
            b += w * jx * jy
            d += w * jy * jy
            g0 += w * jx * resid_rad
            g1 += w * jy * resid_rad
        step = _solve_2x2(a, b, b, d, g0, g1)
        if step is None:
            return None
        px += step[0]
        py += step[1]
        det = a * d - b * b
        cov = (d / det, -b / det, a / det)  # cov_xx, cov_xy, cov_yy
        if math.hypot(step[0], step[1]) < 1e-10:
            break

    cov_xx, cov_xy, cov_yy = cov
    # Eigen-decomposition of the symmetric covariance for the ellipse.
    trace = cov_xx + cov_yy
    disc = math.sqrt(max(0.0, (cov_xx - cov_yy) ** 2 + 4.0 * cov_xy**2))
    lam_max = max(0.0, (trace + disc) / 2.0)
    lam_min = max(0.0, (trace - disc) / 2.0)
    angle_deg = math.degrees(0.5 * math.atan2(2.0 * cov_xy, cov_xx - cov_yy))

    residuals = [
        _wrap_deg(s.bearing_deg - true_bearing_deg((px, py), s.landmark))
        for s in sights
    ]
    residual_rms = math.sqrt(sum(r * r for r in residuals) / len(residuals))

    return Fix(
        x=px,
        y=py,
        cov_xx=cov_xx,
        cov_xy=cov_xy,
        cov_yy=cov_yy,
        ellipse_major=ELLIPSE_SCALE_95 * math.sqrt(lam_max),
        ellipse_minor=ELLIPSE_SCALE_95 * math.sqrt(lam_min),
        ellipse_angle_deg=angle_deg,
        n_sights=len(sights),
        residual_rms_deg=residual_rms,
    )


class DeadReckoner:
    """Dead-reckoning estimate between fixes.

    ``step`` advances the *estimate* using noisy heading/speed (the
    caller advances the truth separately).  Uncertainty ``sigma``
    (metres, 1-sigma radial scale) grows with distance travelled --
    heading error swings the estimate sideways, speed error along
    track -- and slowly with time.  ``apply_fix`` resets the estimate
    to a fix and sigma from its ellipse.
    """

    # Background uncertainty growth per second even at rest (metres).
    TIME_GROWTH_M_PER_S = 0.02

    def __init__(self, x, y, sigma0):
        self.x = float(x)
        self.y = float(y)
        self.sigma = float(sigma0)
        self.distance_since_fix = 0.0

    @property
    def pos(self):
        return (self.x, self.y)

    def step(self, heading_deg, speed, dt, heading_sigma_deg,
             speed_sigma_frac, rng):
        noisy_heading = heading_deg + (
            rng.gauss(0.0, heading_sigma_deg) if heading_sigma_deg > 0 else 0.0
        )
        noisy_speed = speed * (
            1.0 + (rng.gauss(0.0, speed_sigma_frac) if speed_sigma_frac > 0 else 0.0)
        )
        dist = noisy_speed * dt
        theta = math.radians(noisy_heading)
        self.x += dist * math.cos(theta)
        self.y += dist * math.sin(theta)
        self.distance_since_fix += abs(dist)
        growth2 = (
            (abs(dist) * math.radians(heading_sigma_deg)) ** 2
            + (abs(dist) * speed_sigma_frac) ** 2
            + (self.TIME_GROWTH_M_PER_S * dt) ** 2
        )
        self.sigma = math.sqrt(self.sigma**2 + growth2)
        return self.pos

    def apply_fix(self, fix_):
        self.x = fix_.x
        self.y = fix_.y
        # 1-sigma scale from the 95% ellipse major axis.
        self.sigma = fix_.ellipse_major / ELLIPSE_SCALE_95
        self.distance_since_fix = 0.0
        return self.pos
