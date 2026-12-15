"""The COLMAP model onto the drone's GPS: one similarity (scale, rotation, shift) that puts every camera where the
telemetry says the drone was, in metres east / north / up (the datum's frame; up = barometric height above take-off).

The two sensors are not equally good: the GPS is off by metres sideways, the barometer by decimetres in height. So
the fit weighs them apart (sigma_h, sigma_v) and uses a robust loss: a few frames with a bad fix do not pull it.

One thing positions alone cannot tell: when the drone flew a straight line, the map may roll about that line. The
ground decides it then: the dominant plane of the model's points is taken as level (a prior that only matters when
the flight does not decide it; on a curved or back-and-forth flight the positions outweigh it).
"""
import numpy as np


def rotvec_to_matrix(v):
    th = np.linalg.norm(v)
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def umeyama(src, dst, with_scale=True):
    """Least-squares similarity dst ~ s R src + t (Umeyama 1991)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    a, b = src - mu_s, dst - mu_d
    cov = b.T @ a / len(src)
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(src.shape[1])
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[-1, -1] = -1
    R = U @ S @ Vt
    var = (a ** 2).sum() / len(src)
    s = (D * np.diag(S)).sum() / var if with_scale and var > 0 else 1.0
    return s, R, mu_d - s * R @ mu_s


def ground_normal(points, cams, rng):
    """The dominant plane's normal through the model's points (RANSAC), pointing to the side the cameras are on."""
    P = points
    if len(P) > 20000:
        P = P[rng.choice(len(P), 20000, replace=False)]
    if len(P) < 10:
        return None
    ext = np.percentile(P, 95, axis=0) - np.percentile(P, 5, axis=0)
    tol = 0.01 * float(np.linalg.norm(ext))
    best, best_n = None, -1
    for _ in range(300):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-12:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((P - a) @ n) < tol
        if inl.sum() > best_n:
            best, best_n = inl, inl.sum()
    Q = P[best]
    n = np.linalg.svd(Q - Q.mean(0))[2][-1]
    if (cams.mean(0) - Q.mean(0)) @ n < 0:
        n = -n
    return n


def level_rotation(n):
    """A rotation taking unit vector n to +z."""
    z = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, z)
    s, c = np.linalg.norm(v), float(n @ z)
    if s < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    return rotvec_to_matrix(v / s * np.arctan2(s, c))


def georegister(C, P, points, sigma_h=3.0, sigma_v=0.5, seed=0, log=print):
    """C: camera centres in the model (N x 3); P: the same cameras' positions from the telemetry (N x 3, metres east,
    north, up). points: the model's 3D points (for the ground prior). -> (s, R, t, stats)."""
    from scipy.optimize import least_squares
    rng = np.random.default_rng(seed)
    n = len(C)
    if n < 3:
        raise ValueError("fewer than 3 cameras with a position")
    spread = np.linalg.svd(P[:, :2] - P[:, :2].mean(0), compute_uv=False)
    straight = spread[1] < 0.08 * spread[0]

    # 1. Start: the ground made level, then heading, scale and shift on the map (robust 2D fit, RANSAC).
    ng = ground_normal(points, C, rng)
    R0 = level_rotation(ng) if ng is not None else np.eye(3)
    L = (R0 @ C.T).T
    best = None
    thr = 3.0 * sigma_h
    for _ in range(500 if n > 3 else 1):
        i = rng.choice(n, 2, replace=False) if n > 2 else np.arange(n)
        s2, R2, t2 = umeyama(L[i, :2], P[i, :2])
        if not np.isfinite(s2) or s2 <= 0:
            continue
        err = np.linalg.norm((s2 * (R2 @ L[:, :2].T)).T + t2 - P[:, :2], axis=1)
        inl = err < thr
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 2:
        best = np.ones(n, dtype=bool)
    s2, R2, t2 = umeyama(L[best, :2], P[best, :2])
    yaw = np.arctan2(R2[1, 0], R2[0, 0])
    Rz = rotvec_to_matrix(np.array([0, 0, yaw]))
    R_init = Rz @ R0
    tz = np.median(P[best, 2] - s2 * (R_init @ C[best].T).T[:, 2])
    t_init = np.array([t2[0], t2[1], tz])

    # 2. All seven together: GPS sideways, barometer up, a soft "ground is level" (firm on a straight flight).
    sigma_tilt = np.radians(2.0 if straight else 10.0)

    def unpack(x):
        return np.exp(x[3]), rotvec_to_matrix(x[:3]) @ R_init, x[4:]

    def residuals(x):
        s, R, t = unpack(x)
        Q = (s * (R @ C.T)).T + t
        r = [(Q[:, 0] - P[:, 0]) / sigma_h, (Q[:, 1] - P[:, 1]) / sigma_h, (Q[:, 2] - P[:, 2]) / sigma_v]
        if ng is not None:
            up = R @ ng
            r.append(up[:2] / sigma_tilt)
        return np.concatenate(r)

    x0 = np.concatenate([np.zeros(3), [np.log(s2)], t_init])
    sol = least_squares(residuals, x0, loss="soft_l1", f_scale=2.0)
    s, R, t = unpack(sol.x)
    Q = (s * (R @ C.T)).T + t
    eh = np.linalg.norm(Q[:, :2] - P[:, :2], axis=1)
    ev = np.abs(Q[:, 2] - P[:, 2])
    inl = (eh < 3 * sigma_h) & (ev < 3 * sigma_v * 4)
    tilt = np.degrees(np.arccos(np.clip((R @ ng)[2], -1, 1))) if ng is not None else None
    stats = {"cameras": int(n), "inliers": int(inl.sum()), "scale": float(s),
             "median_error_h_m": float(np.median(eh)), "median_error_v_m": float(np.median(ev)),
             "p90_error_h_m": float(np.percentile(eh, 90)), "straight_flight": bool(straight),
             "ground_tilt_deg": None if tilt is None else float(tilt)}
    log(f"  georegistered {n} cameras: scale {s:.4f}, GPS error median {stats['median_error_h_m']:.2f} m "
        f"(90% < {stats['p90_error_h_m']:.2f} m), height error median {stats['median_error_v_m']:.2f} m, "
        f"{stats['inliers']} inliers" + (", straight flight: the ground set the roll" if straight else ""))
    return s, R, t, stats
