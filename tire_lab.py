"""
tire_lab.py  —  AC tyre model  ⇆  Pacejka MF 5.2 / MF 6.2 virtual bench
=========================================================================

Used by:
  - The AC → SVJ converter (batch-fills Pacejka coefficients per axle)
  - The "Tire Lab" GUI tab (renders AC-vs-MF comparison plots live)

Public API
----------
    params            = parse_tyre_section(ini_dict)   # tyres.ini → ACTyreParams
    result            = run_bench(params)               # sweep + fit + plots
    mf52, mf62        = build_svj_pacejka_blocks(result)  # two SVJ pacejka dicts
    mf52              = build_svj_pacejka_block(result)   # backward-compat alias

MF 5.2 vs MF 6.2 output
------------------------
Both blocks use the same fitted lateral (pCy1/pDy1-2/pEy1-2/pKy1-2) and
longitudinal (pCx1/pDx1-2/pEx1-4/pKx1-3) coefficients.

MF62 extends MF52 with:
  Lateral   — pDy3=0, pEy3-5=0, pKy3-7 (camber stiffness), pHy1-3=0,
               pVy3 = −CAMBER_GAIN (AC camber thrust → MF vertical shift),
               pVy4=0, pPy1-2=0 (pressure terms; AC uses a scalar multiplier)
  Longitudinal — pDx3=0, pHx1-2=0, pVx1-2=0, pPx1-4=0
  Combined  — rBx/rBy/rCx/rCy typical defaults (not fitted from AC data)

The bench is intentionally self-contained; no dependency on Gradio.

Provenance: the "AC forward model" below is NOT Kunos' tyre model and has not been checked against the game.  It is a
simplified model of our own, written from the meaning of the tyres.ini parameters, with a brush-style curve shape.  No
code or data of Assetto Corsa is used here (see THIRD_PARTY_NOTICES.md).  The fitted Pacejka sets are approximate.
"""

from __future__ import annotations

import io
import json
import math
from dataclasses import dataclass, asdict, field
from pathlib import Path
from typing import Optional

import numpy as np
from scipy.optimize import least_squares
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from ac_parsers import parse_lut as _parse_lut


# ─────────────────────────────────────────────────────────────────────────────
# 1.  AC tyre parameters
# ─────────────────────────────────────────────────────────────────────────────

@dataclass
class ACTyreParams:
    """Subset of tyres.ini fields used by the planar (no transient) tyre model."""
    name: str = "AC_tyre"
    axle: str = "front"

    FZ0: float = 3500.0
    DY0: float = 1.55
    DY1: float = -0.10
    LS_EXPY: float = 0.85
    DX0: float = 1.60
    DX1: float = -0.08
    LS_EXPX: float = 0.90
    K_a: float = 22.0
    K_k: float = 18.0
    FLEX: float = 0.00018
    CAMBER_GAIN: float = 1.10
    KINETIC_RATIO: float = 0.92
    FALLOFF_SPEED: float = 1.0   # CSP: post-peak slip sharpness (1=gradual … 7+=sharp slick)
    PRESSURE_REF_PSI: float = 27.0
    PRESSURE_NOW_PSI: float = 27.0
    PRESSURE_GAIN: float = 0.005

    source: str = "defaults"     # "defaults"|"tyres.ini"|"mixed"|"csp_extended"|"csp_mixed"|"csp_lut"


#: the tyre plots are written as JPEG (a fraction of the size of a PNG, and they are only looked at)
_JPG = {"quality": 85, "optimize": True}

def _f(raw, default: Optional[float]) -> Optional[float]:
    try:
        return float(raw)
    except (TypeError, ValueError):
        return default


# ─── LUT friction helpers (CSP DY_CURVE / DX_CURVE format) ──────────────────

def _lut_interp(pairs: list, x: float) -> float:
    """Linear interpolation on sorted (x, y) LUT pairs.  Clamps at ends."""
    if not pairs:
        return 0.0
    xs = [p[0] for p in pairs]
    ys = [p[1] for p in pairs]
    if x <= xs[0]:
        return float(ys[0])
    if x >= xs[-1]:
        return float(ys[-1])
    for i in range(len(xs) - 1):
        if xs[i] <= x <= xs[i + 1]:
            t = (x - xs[i]) / (xs[i + 1] - xs[i])
            return float(ys[i] + t * (ys[i + 1] - ys[i]))
    return float(ys[-1])


def _fit_mu_lut(pairs: list, fz0: float) -> tuple[float, float]:
    """
    Fit DY0, DY1 from a (Fz_N, mu) friction LUT using linear regression.

    The CSP brush model with LS_EXPY=1 reduces to:
        mu(Fz) = DY0 + DY1 * (Fz/FZ0 − 1)

    We sample the LUT at several load fractions around FZ0, then solve the
    2-parameter OLS system.  Returns (DY0, DY1) ready to drop into ACTyreParams.
    DY0 ≥ 0.01 is guaranteed; DY1 is unconstrained (typically negative).
    """
    fracs = np.array([0.25, 0.43, 0.67, 1.0, 1.43, 2.0, 2.33])
    sample_fz = fracs * fz0
    mu_vals = np.array([_lut_interp(pairs, fz) for fz in sample_fz])
    x = fracs - 1.0                                  # (fz_n − 1)
    A = np.column_stack([np.ones_like(x), x])
    coeff, *_ = np.linalg.lstsq(A, mu_vals, rcond=None)
    dy0 = max(float(coeff[0]), 0.01)
    dy1 = float(coeff[1])
    return dy0, dy1


def _read_tyre_lut(data_dir: Path, ref: str) -> Optional[list]:
    """Resolve and parse a tyre friction LUT referenced in tyres.ini."""
    ref = str(ref).strip().strip('"').strip("'")
    candidate = data_dir / ref
    if not candidate.is_file():
        alt = data_dir / (ref + ".lut")
        if alt.is_file():
            candidate = alt
        else:
            return None
    try:
        return _parse_lut(candidate.read_text(encoding="utf-8", errors="replace"))
    except OSError:
        return None


def _is_csp_tyre(sec: dict) -> bool:
    """
    Detect CSP Extended Physics tyre format.

    CSP tyres carry load-exponent / falloff keys (LS_EXPY, FALLOFF_LEVEL,
    FRICTION_LIMIT_ANGLE) but omit the classic Pacejka slope coefficients
    (BY0, BX0) and shape factors (CY, CX).  Both conditions must hold so we
    don't accidentally flag a vanilla tyre that happens to have a stray key.
    """
    has_csp = any(sec.get(k) is not None
                  for k in ("LS_EXPY", "FALLOFF_LEVEL", "FRICTION_LIMIT_ANGLE"))
    has_pacejka = any(sec.get(k) is not None
                      for k in ("BY0", "BX0", "CY", "CX"))
    return has_csp and not has_pacejka


def parse_tyre_section(parsed_ini: dict, section: str = "FRONT",
                       axle: str = "front",
                       data_dir: Optional[Path] = None) -> ACTyreParams:
    """
    Build an ACTyreParams from an already-parsed `tyres.ini` dict.
    Missing fields fall back to defaults. Section name is typically
    'FRONT' or 'REAR'; modern AC uses numbered sections like 'FRONT_1'.
    """
    sec = parsed_ini.get(section) or {}
    # AC also uses numbered suffixes for compound sets: FRONT_1, FRONT_2…
    if not sec:
        for k in parsed_ini.keys():
            if k.startswith(section + "_"):
                sec = parsed_ini[k]
                break

    d = ACTyreParams(axle=axle, name=f"AC_{axle}")
    matched = 0

    mapping = {
        "FZ0":               ("FZ0",               d.FZ0),
        "DY0":               ("DY0",               d.DY0),
        "DY1":               ("DY1",               d.DY1),
        "LS_EXPY":           ("LS_EXPY",           d.LS_EXPY),
        "DX0":               ("DX0",               d.DX0),
        "DX1":               ("DX1",               d.DX1),
        "LS_EXPX":           ("LS_EXPX",           d.LS_EXPX),
        "FLEX":              ("FLEX",              d.FLEX),
        "CAMBER":            ("CAMBER_GAIN",       d.CAMBER_GAIN),
        "CAMBER_GAIN":       ("CAMBER_GAIN",       d.CAMBER_GAIN),
        "PRESSURE_STATIC":   ("PRESSURE_REF_PSI",  d.PRESSURE_REF_PSI),
        "PRESSURE_IDEAL":    ("PRESSURE_REF_PSI",  d.PRESSURE_REF_PSI),
    }
    for key, (attr, dflt) in mapping.items():
        v = _f(sec.get(key), None)
        if v is not None:
            setattr(d, attr, v)
            matched += 1

    # ── CSP LUT-based friction (DY_CURVE / DX_CURVE) ────────────────────────
    # Advanced CSP tyres store friction as load-indexed LUT files (Fz_N → μ)
    # rather than scalar DY0/DY1.  In this format DY0=DY1=DX0=DX1=0 in the ini
    # and LS_EXPY=0 acts as a sentinel.  We detect this when DY_CURVE is present
    # AND DY0 is still zero after standard mapping, then fit DY0/DY1 from the LUT
    # via linear regression (equivalent to LS_EXPY=1 model).  This gives the
    # sweep generator realistic peak forces to fit Pacejka coefficients against.
    is_lut_friction = False
    if data_dir is not None:
        dy_curve_ref = sec.get("DY_CURVE")
        dx_curve_ref = sec.get("DX_CURVE")

        if dy_curve_ref is not None and abs(d.DY0) < 1e-6:
            dy_lut = _read_tyre_lut(data_dir, dy_curve_ref)
            if dy_lut:
                d.DY0, d.DY1 = _fit_mu_lut(dy_lut, d.FZ0)
                d.LS_EXPY = 1.0   # linear load model; non-linearity baked into LUT fit
                matched += 2
                is_lut_friction = True

        if dx_curve_ref is not None and abs(d.DX0) < 1e-6:
            dx_lut = _read_tyre_lut(data_dir, dx_curve_ref)
            if dx_lut:
                d.DX0, d.DX1 = _fit_mu_lut(dx_lut, d.FZ0)
                d.LS_EXPX = 1.0
                matched += 2
                is_lut_friction = True

    # ── CSP Extended Physics tyre parameters ─────────────────────────────────
    # Detected when LS_EXPY / FALLOFF_LEVEL / FRICTION_LIMIT_ANGLE are present
    # without classic Pacejka BY0/BX0/CY/CX.  Three additional mappings:
    #
    #   FRICTION_LIMIT_ANGLE (deg) → K_a
    #     The angle at which peak lateral force occurs.
    #     From the brush model: α_peak = mu*(1+FLEX*FZ0) / K_a  →
    #     K_a = DY0 * (1 + FLEX*FZ0) / radians(FRICTION_LIMIT_ANGLE)
    #
    #   FALLOFF_LEVEL → KINETIC_RATIO
    #     CSP's explicit kinetic/peak ratio; replaces the XMU heuristic.
    #
    #   CX_MULT → K_k scale
    #     CSP multiplier on longitudinal stiffness.
    is_csp = _is_csp_tyre(sec)
    if is_csp:
        fla = _f(sec.get("FRICTION_LIMIT_ANGLE"), None)
        if fla is not None and fla > 0.0 and d.DY0 > 0.0:
            fla_rad = math.radians(fla)
            # α_peak = DY0*(1+FLEX*FZ0)/K_a  →  solve for K_a
            d.K_a = d.DY0 * (1.0 + d.FLEX * d.FZ0) / fla_rad
            matched += 1

        falloff = _f(sec.get("FALLOFF_LEVEL"), None)
        if falloff is not None and 0.0 < falloff < 1.0:
            d.KINETIC_RATIO = falloff
            matched += 1

        fs = _f(sec.get("FALLOFF_SPEED"), None)
        if fs is not None and fs > 0.0:
            d.FALLOFF_SPEED = fs
            matched += 1

        cx_mult = _f(sec.get("CX_MULT"), None)
        if cx_mult is not None and cx_mult > 0.0:
            d.K_k = 18.0 * cx_mult   # scale default longitudinal stiffness
            matched += 1

    # Optional: derive kinetic ratio from XMU if present (XMU ≈ μ_kin / μ_peak)
    # Only applies for vanilla AC tyres (CSP uses FALLOFF_LEVEL instead; CSP's
    # XMU is often < 0.5 and used for a different purpose).
    if not is_csp:
        xmu = _f(sec.get("XMU"), None)
        if xmu is not None and 0.5 < xmu < 1.0:
            d.KINETIC_RATIO = xmu
            matched += 1

    if is_lut_friction and matched >= 4:
        d.source = "csp_lut"
    elif is_lut_friction:
        d.source = "csp_mixed"
    elif is_csp and matched >= 4:
        d.source = "csp_extended"
    elif is_csp and matched > 0:
        d.source = "csp_mixed"
    elif matched == 0:
        d.source = "defaults"
    elif matched < 4:
        d.source = "mixed"
    else:
        d.source = "tyres.ini"
    return d


# ─────────────────────────────────────────────────────────────────────────────
# 2.  AC forward model (brush with saturation)
# ─────────────────────────────────────────────────────────────────────────────

def _mu_lat(Fz, p: ACTyreParams):
    fz_n = Fz / p.FZ0
    pr = 1.0 - p.PRESSURE_GAIN * (p.PRESSURE_NOW_PSI - p.PRESSURE_REF_PSI)
    return (p.DY0 + p.DY1 * (fz_n - 1.0)) * np.power(fz_n, p.LS_EXPY - 1.0) * pr


def _mu_long(Fz, p: ACTyreParams):
    fz_n = Fz / p.FZ0
    pr = 1.0 - p.PRESSURE_GAIN * (p.PRESSURE_NOW_PSI - p.PRESSURE_REF_PSI)
    return (p.DX0 + p.DX1 * (fz_n - 1.0)) * np.power(fz_n, p.LS_EXPX - 1.0) * pr


def _K_lat(Fz, p):  return p.K_a * Fz / (1.0 + p.FLEX * Fz)
def _K_long(Fz, p): return p.K_k * Fz / (1.0 + p.FLEX * Fz)


def _shape(u, kin, sigma=1.6):
    """
    Normalised slip-curve shape.  sigma controls post-peak sharpness:
      sigma = 1.6 / sqrt(FALLOFF_SPEED)
    Default sigma=1.6 corresponds to FALLOFF_SPEED=1 (gradual/vanilla).
    """
    bell = np.exp(-((np.maximum(u, 0.0) - 1.0) ** 2) / (sigma ** 2))
    pure = 2.0 * u / (1.0 + u * u)
    return pure * bell + kin * (1.0 - bell) * np.tanh(u * 1.5)


def _sigma(p: ACTyreParams) -> float:
    """Convert FALLOFF_SPEED → _shape() sigma.  sigma = 1.6 / sqrt(FALLOFF_SPEED)."""
    return float(np.clip(1.6 / math.sqrt(max(p.FALLOFF_SPEED, 1e-3)), 0.25, 4.0))


def ac_fy(alpha, Fz, gamma, p: ACTyreParams):
    alpha = np.asarray(alpha, float); Fz = np.asarray(Fz, float); gamma = np.asarray(gamma, float)
    mu = _mu_lat(Fz, p); Cα = _K_lat(Fz, p)
    peak = mu * Fz; α_p = peak / np.maximum(Cα, 1e-3)
    s = alpha / np.maximum(α_p, 1e-4)
    return np.sign(s) * peak * _shape(np.abs(s), p.KINETIC_RATIO, _sigma(p)) - p.CAMBER_GAIN * gamma * Fz


def ac_fx(kappa, Fz, gamma, p: ACTyreParams):
    kappa = np.asarray(kappa, float); Fz = np.asarray(Fz, float)
    mu = _mu_long(Fz, p); Cκ = _K_long(Fz, p)
    peak = mu * Fz; κ_p = peak / np.maximum(Cκ * Fz, 1e-3)
    s = kappa / np.maximum(κ_p, 1e-4)
    return np.sign(s) * peak * _shape(np.abs(s), p.KINETIC_RATIO, _sigma(p))


# ─────────────────────────────────────────────────────────────────────────────
# 3.  Pacejka MF 5.2 — pure slip (implementation matches WP2 bench)
# ─────────────────────────────────────────────────────────────────────────────

def mf_lat(alpha, Fz, Fz0, theta):
    pCy1, pDy1, pDy2, pEy1, pEy2, pKy1, pKy2 = theta
    dfz = (Fz - Fz0) / Fz0
    C = pCy1
    D = (pDy1 + pDy2 * dfz) * Fz
    K = pKy1 * Fz0 * np.sin(2.0 * np.arctan(Fz / (np.maximum(pKy2, 1e-3) * Fz0)))
    B = K / np.maximum(C * D, 1e-3)
    E = np.clip(pEy1 + pEy2 * dfz, -10.0, 0.99)
    Bx = B * alpha
    return D * np.sin(C * np.arctan(Bx - E * (Bx - np.arctan(Bx))))


def mf_long(kappa, Fz, Fz0, theta):
    pCx1, pDx1, pDx2, pEx1, pEx2, pEx3, pEx4, pKx1, pKx2, pKx3 = theta
    dfz = (Fz - Fz0) / Fz0
    C = pCx1
    D = (pDx1 + pDx2 * dfz) * Fz
    K = (pKx1 + pKx2 * dfz) * Fz * np.exp(pKx3 * dfz)
    B = K / np.maximum(C * D, 1e-3)
    E = np.clip((pEx1 + pEx2 * dfz + pEx3 * dfz ** 2) * (1.0 - pEx4 * np.sign(kappa)),
                -10.0, 0.99)
    Bx = B * kappa
    return D * np.sin(C * np.arctan(Bx - E * (Bx - np.arctan(Bx))))


def mf62_fy(alpha, Fz, Fz0, lat_params: dict, gamma):
    """
    MF 6.2 lateral force — same pure-slip shape as MF52 but with camber
    vertical shift SVy = Fz * pVy3 * gamma  (pVy4 = pDy3 = 0 in our mapping).

    lat_params : dict with keys pCy1, pDy1, pDy2, pEy1, pEy2, pKy1, pKy2, pVy3
    """
    alpha = np.asarray(alpha, float)
    Fz    = np.asarray(Fz, float)
    gamma = np.asarray(gamma, float)
    pCy1 = lat_params["pCy1"]; pDy1 = lat_params["pDy1"]; pDy2 = lat_params["pDy2"]
    pEy1 = lat_params["pEy1"]; pEy2 = lat_params["pEy2"]
    pKy1 = lat_params["pKy1"]; pKy2 = lat_params["pKy2"]
    pVy3 = lat_params.get("pVy3", 0.0)
    dfz  = (Fz - Fz0) / Fz0
    C    = pCy1
    D    = (pDy1 + pDy2 * dfz) * Fz
    K    = pKy1 * Fz0 * np.sin(2.0 * np.arctan(Fz / (np.maximum(pKy2, 1e-3) * Fz0)))
    B    = K / np.maximum(C * D, 1e-3)
    E    = np.clip(pEy1 + pEy2 * dfz, -10.0, 0.99)
    Bx   = B * alpha
    Fy0  = D * np.sin(C * np.arctan(Bx - E * (Bx - np.arctan(Bx))))
    SVy  = Fz * pVy3 * gamma          # camber vertical shift
    return Fy0 + SVy


# ─────────────────────────────────────────────────────────────────────────────
# 4.  Sweep + fit
# ─────────────────────────────────────────────────────────────────────────────

FZ_LEVELS = np.array([1500.0, 2500.0, 3500.0, 5000.0, 7000.0])
GAMMA_LEVELS = np.array([0.0, np.deg2rad(-2.0)])


def sweep(p: ACTyreParams) -> dict:
    α = np.deg2rad(np.linspace(-12.0, 12.0, 121))
    κ = np.linspace(-0.25, 0.25, 121)
    lat, lon = [], []
    for Fz in FZ_LEVELS:
        for γ in GAMMA_LEVELS:
            Fy = ac_fy(α, np.full_like(α, Fz), np.full_like(α, γ), p)
            for a, fy in zip(α, Fy):
                lat.append((float(Fz), float(γ), float(a), float(fy)))
        Fx = ac_fx(κ, np.full_like(κ, Fz), np.zeros_like(κ), p)
        for k, fx in zip(κ, Fx):
            lon.append((float(Fz), 0.0, float(k), float(fx)))
    return {"lateral": lat, "longitudinal": lon}


def _fit_lat(data, Fz0):
    rows = [r for r in data["lateral"] if abs(r[1]) < 1e-6]
    Fz = np.array([r[0] for r in rows]); α = np.array([r[2] for r in rows])
    Fy = np.array([r[3] for r in rows])
    θ0 = np.array([1.30, 1.50, -0.10, -0.20, 0.10, 22.0, 1.5])
    lo = np.array([1.05, 0.50, -1.50, -10.0, -2.0, 1.0, 0.05])
    hi = np.array([2.00, 3.50,  1.50,   0.99,  2.0, 80.0, 20.0])
    res = least_squares(lambda t: mf_lat(α, Fz, Fz0, t) - Fy, θ0,
                        bounds=(lo, hi), method="trf", max_nfev=10000)
    yhat = mf_lat(α, Fz, Fz0, res.x)
    ss_res = float(np.sum((Fy - yhat) ** 2))
    ss_tot = float(np.sum((Fy - np.mean(Fy)) ** 2))
    # ss_tot can be 0 when every Fy is the same value (degenerate axle —
    # e.g. lm_chevy_cheyenne_v2's truck tyres trip this). Report r²=NaN
    # rather than crashing the entire conversion.
    r2 = float(1.0 - ss_res / ss_tot) if ss_tot > 0 else float("nan")
    keys = ["pCy1", "pDy1", "pDy2", "pEy1", "pEy2", "pKy1", "pKy2"]
    return {
        "params": dict(zip(keys, [float(v) for v in res.x])),
        "Fz0": float(Fz0),
        "rmse_N": float(np.sqrt(np.mean((Fy - yhat) ** 2))),
        "r2": r2,
        "n_points": int(len(Fy)),
    }


def _fit_long(data, Fz0):
    rows = data["longitudinal"]
    Fz = np.array([r[0] for r in rows]); κ = np.array([r[2] for r in rows])
    Fx = np.array([r[3] for r in rows])
    θ0 = np.array([1.65, 1.55, -0.10, -0.50, 0.10, 0.05, 0.0, 22.0, -0.20, 0.10])
    lo = np.array([1.20, 0.50, -1.50, -10.0, -5.0, -5.0, -1.0, 1.0, -5.0, -2.0])
    hi = np.array([2.20, 3.50,  1.50,   0.99,  5.0,  5.0,  1.0, 80.0, 5.0, 2.0])
    res = least_squares(lambda t: mf_long(κ, Fz, Fz0, t) - Fx, θ0,
                        bounds=(lo, hi), method="trf", max_nfev=10000)
    yhat = mf_long(κ, Fz, Fz0, res.x)
    ss_res = float(np.sum((Fx - yhat) ** 2))
    ss_tot = float(np.sum((Fx - np.mean(Fx)) ** 2))
    # ss_tot can be 0 when every Fx is the same value (degenerate axle).
    r2 = float(1.0 - ss_res / ss_tot) if ss_tot > 0 else float("nan")
    keys = ["pCx1", "pDx1", "pDx2", "pEx1", "pEx2", "pEx3", "pEx4",
            "pKx1", "pKx2", "pKx3"]
    return {
        "params": dict(zip(keys, [float(v) for v in res.x])),
        "Fz0": float(Fz0),
        "rmse_N": float(np.sqrt(np.mean((Fx - yhat) ** 2))),
        "r2": r2,
        "n_points": int(len(Fx)),
    }


# ─────────────────────────────────────────────────────────────────────────────
# 5.  Plots
# ─────────────────────────────────────────────────────────────────────────────

COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd"]


def plot_lateral_png(data, fit_y, p: ACTyreParams) -> bytes:
    α_plot = np.deg2rad(np.linspace(-12, 12, 240))
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2))
    ax = axes[0]
    theta = np.array(list(fit_y["params"].values()))
    for i, Fz in enumerate(FZ_LEVELS):
        Fy_ac = ac_fy(α_plot, np.full_like(α_plot, Fz), np.zeros_like(α_plot), p)
        ax.plot(np.rad2deg(α_plot), Fy_ac / 1000.0, color=COLORS[i % 5], lw=2.0,
                label=f"AC  Fz={Fz/1000:.1f} kN")
        Fy_mf = mf_lat(α_plot, np.full_like(α_plot, Fz), fit_y["Fz0"], theta)
        ax.plot(np.rad2deg(α_plot), Fy_mf / 1000.0, color=COLORS[i % 5], lw=1.0, ls="--",
                label=f"MF  Fz={Fz/1000:.1f} kN")
    ax.set_xlabel("Slip angle α [deg]"); ax.set_ylabel("Lateral force Fy [kN]")
    ax.set_title(f"Lateral — AC (solid) vs Pacejka MF 5.2 (dashed)\n"
                 f"R² = {fit_y['r2']:.4f}   RMSE = {fit_y['rmse_N']:.0f} N")
    ax.grid(alpha=0.3); ax.axhline(0, color="k", lw=0.5); ax.axvline(0, color="k", lw=0.5)
    ax.legend(fontsize=7, ncol=2, loc="lower right")

    ax = axes[1]
    rows = [r for r in data["lateral"] if abs(r[1]) < 1e-6]
    Fz_a = np.array([r[0] for r in rows]); α_a = np.array([r[2] for r in rows])
    Fy_a = np.array([r[3] for r in rows])
    err = Fy_a - mf_lat(α_a, Fz_a, fit_y["Fz0"], theta)
    sc = ax.scatter(np.rad2deg(α_a), err, c=Fz_a / 1000.0, cmap="viridis", s=10)
    ax.set_xlabel("Slip angle α [deg]"); ax.set_ylabel("AC − MF residual [N]")
    ax.set_title("Residual cloud (γ = 0)")
    ax.grid(alpha=0.3); ax.axhline(0, color="k", lw=0.5)
    plt.colorbar(sc, ax=ax, label="Fz [kN]")
    fig.tight_layout()
    buf = io.BytesIO(); fig.savefig(buf, format="jpg", dpi=140, pil_kwargs=_JPG); plt.close(fig)
    return buf.getvalue()


def plot_longitudinal_png(data, fit_x, p: ACTyreParams) -> bytes:
    κ_plot = np.linspace(-0.25, 0.25, 240)
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2))
    ax = axes[0]
    theta = np.array(list(fit_x["params"].values()))
    for i, Fz in enumerate(FZ_LEVELS):
        Fx_ac = ac_fx(κ_plot, np.full_like(κ_plot, Fz), np.zeros_like(κ_plot), p)
        ax.plot(κ_plot, Fx_ac / 1000.0, color=COLORS[i % 5], lw=2.0,
                label=f"AC  Fz={Fz/1000:.1f} kN")
        Fx_mf = mf_long(κ_plot, np.full_like(κ_plot, Fz), fit_x["Fz0"], theta)
        ax.plot(κ_plot, Fx_mf / 1000.0, color=COLORS[i % 5], lw=1.0, ls="--",
                label=f"MF  Fz={Fz/1000:.1f} kN")
    ax.set_xlabel("Slip ratio κ [-]"); ax.set_ylabel("Longitudinal force Fx [kN]")
    ax.set_title(f"Longitudinal — AC (solid) vs Pacejka MF 5.2 (dashed)\n"
                 f"R² = {fit_x['r2']:.4f}   RMSE = {fit_x['rmse_N']:.0f} N")
    ax.grid(alpha=0.3); ax.axhline(0, color="k", lw=0.5); ax.axvline(0, color="k", lw=0.5)
    ax.legend(fontsize=7, ncol=2, loc="lower right")

    ax = axes[1]
    rows = data["longitudinal"]
    Fz_a = np.array([r[0] for r in rows]); κ_a = np.array([r[2] for r in rows])
    Fx_a = np.array([r[3] for r in rows])
    err = Fx_a - mf_long(κ_a, Fz_a, fit_x["Fz0"], theta)
    sc = ax.scatter(κ_a, err, c=Fz_a / 1000.0, cmap="viridis", s=10)
    ax.set_xlabel("Slip ratio κ [-]"); ax.set_ylabel("AC − MF residual [N]")
    ax.set_title("Residual cloud")
    ax.grid(alpha=0.3); ax.axhline(0, color="k", lw=0.5)
    plt.colorbar(sc, ax=ax, label="Fz [kN]")
    fig.tight_layout()
    buf = io.BytesIO(); fig.savefig(buf, format="jpg", dpi=140, pil_kwargs=_JPG); plt.close(fig)
    return buf.getvalue()


def plot_mu_vs_fz_png(fit_y, fit_x, p: ACTyreParams) -> bytes:
    Fz = np.linspace(500.0, 8000.0, 200)
    mu_y_ac = _mu_lat(Fz, p); mu_x_ac = _mu_long(Fz, p)
    th_y = np.array(list(fit_y["params"].values()))
    th_x = np.array(list(fit_x["params"].values()))
    dfz = (Fz - fit_y["Fz0"]) / fit_y["Fz0"]
    mu_y_mf = th_y[1] + th_y[2] * dfz
    mu_x_mf = th_x[1] + th_x[2] * dfz

    fig, ax = plt.subplots(figsize=(8, 5))
    ax.plot(Fz / 1000, mu_y_ac, color=COLORS[0], lw=2.0, label="AC  μy")
    ax.plot(Fz / 1000, mu_y_mf, color=COLORS[0], lw=1.0, ls="--", label="MF  μy")
    ax.plot(Fz / 1000, mu_x_ac, color=COLORS[1], lw=2.0, label="AC  μx")
    ax.plot(Fz / 1000, mu_x_mf, color=COLORS[1], lw=1.0, ls="--", label="MF  μx")
    ax.axvline(p.FZ0 / 1000, color="grey", lw=0.7, ls=":")
    ax.text(p.FZ0 / 1000, ax.get_ylim()[1] * 0.95, " Fz0", color="grey",
            va="top", fontsize=9)
    ax.set_xlabel("Vertical load Fz [kN]"); ax.set_ylabel("Peak friction μ [-]")
    ax.set_title("Load sensitivity — peak μ vs Fz"); ax.grid(alpha=0.3); ax.legend()
    fig.tight_layout()
    buf = io.BytesIO(); fig.savefig(buf, format="jpg", dpi=140, pil_kwargs=_JPG); plt.close(fig)
    return buf.getvalue()


def plot_mf62_camber_png(fit_y: dict, p: ACTyreParams) -> bytes:
    """
    Two-panel MF 6.2 camber plot.

    Left  — Fy vs α at Fz0 for γ = 0°, ±3°: AC solid, MF62 dashed.
            Demonstrates that pVy3 = −CAMBER_GAIN shifts the MF62 curve
            to match AC's linear camber thrust.
    Right — Camber thrust (Fy at α = 0) vs γ for 3 load levels:
            AC solid, MF62 dashed.  The slopes should coincide.
    """
    lat_params = dict(fit_y["params"])      # MF52 fitted keys
    lat_params["pVy3"] = -p.CAMBER_GAIN     # inject MF62 camber coefficient
    Fz0 = fit_y["Fz0"]

    α_plot  = np.deg2rad(np.linspace(-12, 12, 240))
    γ_plot  = np.deg2rad(np.linspace(-5, 5, 200))
    gammas  = [0.0, np.deg2rad(3.0), np.deg2rad(-3.0)]
    labels  = ["γ = 0°", "γ = +3°", "γ = −3°"]
    cam_colors = [COLORS[0], COLORS[1], COLORS[2]]

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2))

    # ── Left: Fy vs α at multiple camber angles ───────────────────────────────
    ax = axes[0]
    for γ_val, lbl, col in zip(gammas, labels, cam_colors):
        Fy_ac  = ac_fy(α_plot, np.full_like(α_plot, Fz0),
                       np.full_like(α_plot, γ_val), p)
        Fy_mf6 = mf62_fy(α_plot, np.full_like(α_plot, Fz0), Fz0,
                          lat_params, γ_val)
        ax.plot(np.rad2deg(α_plot), Fy_ac  / 1000.0, color=col, lw=2.0,
                label=f"AC  {lbl}")
        ax.plot(np.rad2deg(α_plot), Fy_mf6 / 1000.0, color=col, lw=1.0,
                ls="--", label=f"MF62 {lbl}")
    ax.set_xlabel("Slip angle α [deg]")
    ax.set_ylabel("Lateral force Fy [kN]")
    ax.set_title(
        f"MF 6.2 camber sensitivity  (Fz = {Fz0/1000:.1f} kN)\n"
        f"AC (solid) vs MF 6.2 (dashed)  —  pVy3 = {-p.CAMBER_GAIN:.4f}"
    )
    ax.grid(alpha=0.3)
    ax.axhline(0, color="k", lw=0.5); ax.axvline(0, color="k", lw=0.5)
    ax.legend(fontsize=7, ncol=2, loc="lower right")

    # ── Right: camber thrust (Fy at α=0) vs γ for 3 Fz levels ────────────────
    ax = axes[1]
    for i, Fz in enumerate([Fz0 * 0.5, Fz0, Fz0 * 1.5]):
        col = COLORS[i % 5]
        ct_ac  = ac_fy(0.0, np.full_like(γ_plot, Fz), γ_plot, p)
        ct_mf6 = mf62_fy(0.0, np.full_like(γ_plot, Fz), Fz0, lat_params, γ_plot)
        lbl = f"Fz = {Fz/1000:.1f} kN"
        ax.plot(np.rad2deg(γ_plot), ct_ac  / 1000.0, color=col, lw=2.0,
                label=f"AC  {lbl}")
        ax.plot(np.rad2deg(γ_plot), ct_mf6 / 1000.0, color=col, lw=1.0,
                ls="--", label=f"MF62 {lbl}")
    ax.set_xlabel("Camber angle γ [deg]")
    ax.set_ylabel("Camber thrust Fy  (α = 0) [kN]")
    ax.set_title(
        f"Camber thrust vs γ  (α = 0)\n"
        f"CAMBER_GAIN = {p.CAMBER_GAIN:.4f}  →  pVy3 = {-p.CAMBER_GAIN:.4f}"
    )
    ax.grid(alpha=0.3)
    ax.axhline(0, color="k", lw=0.5); ax.axvline(0, color="k", lw=0.5)
    ax.legend(fontsize=7, ncol=2, loc="upper right")

    fig.tight_layout()
    buf = io.BytesIO()
    fig.savefig(buf, format="jpg", dpi=140, pil_kwargs=_JPG)
    plt.close(fig)
    return buf.getvalue()


def plot_mf62_lateral_png(data, fit_y: dict, p: ACTyreParams) -> bytes:
    """
    MF 6.2 lateral — mirrors the layout of plot_lateral_png but uses mf62_fy.

    Left  — Fy vs α at all five Fz levels (γ = 0): AC solid, MF62 dashed.
             Shows overall fit quality (same as MF52 at zero camber).
    Right — Residual cloud split by camber angle: γ = 0 in one colour,
             γ ≠ 0 in another, demonstrating that MF62 also captures the
             camber-induced shift that MF52 misses.
    """
    lat_params = dict(fit_y["params"])
    lat_params["pVy3"] = -p.CAMBER_GAIN
    Fz0 = fit_y["Fz0"]

    α_plot = np.deg2rad(np.linspace(-12, 12, 240))

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2))

    # ── Left: Fy vs α for all Fz levels at γ = 0 ────────────────────────────
    ax = axes[0]
    for i, Fz in enumerate(FZ_LEVELS):
        Fy_ac  = ac_fy(α_plot, np.full_like(α_plot, Fz), np.zeros_like(α_plot), p)
        Fy_mf6 = mf62_fy(α_plot, np.full_like(α_plot, Fz), Fz0, lat_params, 0.0)
        ax.plot(np.rad2deg(α_plot), Fy_ac  / 1000.0, color=COLORS[i % 5], lw=2.0,
                label=f"AC  Fz={Fz/1000:.1f} kN")
        ax.plot(np.rad2deg(α_plot), Fy_mf6 / 1000.0, color=COLORS[i % 5], lw=1.0,
                ls="--", label=f"MF62 Fz={Fz/1000:.1f} kN")

    # Compute an MF62 R² across all Fz / γ sweep points
    rows = data["lateral"]
    Fz_a = np.array([r[0] for r in rows])
    γ_a  = np.array([r[1] for r in rows])
    α_a  = np.array([r[2] for r in rows])
    Fy_a = np.array([r[3] for r in rows])
    Fy62 = mf62_fy(α_a, Fz_a, Fz0, lat_params, γ_a)
    ss_res = float(np.sum((Fy_a - Fy62) ** 2))
    ss_tot = float(np.sum((Fy_a - np.mean(Fy_a)) ** 2))
    r2_62  = 1.0 - ss_res / ss_tot if ss_tot > 0 else float("nan")
    rmse62 = float(np.sqrt(np.mean((Fy_a - Fy62) ** 2)))

    ax.set_xlabel("Slip angle α [deg]")
    ax.set_ylabel("Lateral force Fy [kN]")
    ax.set_title(
        f"Lateral — AC (solid) vs Pacejka MF 6.2 (dashed)  [γ = 0]\n"
        f"R² = {r2_62:.4f}   RMSE = {rmse62:.0f} N   pVy3 = {-p.CAMBER_GAIN:.4f}"
    )
    ax.grid(alpha=0.3)
    ax.axhline(0, color="k", lw=0.5)
    ax.axvline(0, color="k", lw=0.5)
    ax.legend(fontsize=7, ncol=2, loc="lower right")

    # ── Right: residual cloud, γ=0 vs γ≠0 ───────────────────────────────────
    ax = axes[1]
    mask0 = np.abs(γ_a) < 1e-6
    err   = Fy_a - Fy62
    ax.scatter(np.rad2deg(α_a[ mask0]), err[ mask0], s=10,
               color=COLORS[0], alpha=0.6, label="γ = 0°")
    ax.scatter(np.rad2deg(α_a[~mask0]), err[~mask0], s=10,
               color=COLORS[1], alpha=0.6, label=f"γ = ±{np.rad2deg(GAMMA_LEVELS[1]):.0f}°")
    ax.set_xlabel("Slip angle α [deg]")
    ax.set_ylabel("AC − MF62 residual [N]")
    ax.set_title("MF 6.2 residual (all Fz, both camber angles)")
    ax.grid(alpha=0.3)
    ax.axhline(0, color="k", lw=0.5)
    ax.legend(fontsize=8)

    fig.tight_layout()
    buf = io.BytesIO()
    fig.savefig(buf, format="jpg", dpi=140, pil_kwargs=_JPG)
    plt.close(fig)
    return buf.getvalue()


# ─────────────────────────────────────────────────────────────────────────────
# 6.  Public bench entry point
# ─────────────────────────────────────────────────────────────────────────────

@dataclass
class BenchResult:
    params:            ACTyreParams
    fit_lateral:       dict
    fit_longitudinal:  dict
    lateral_png:       bytes           # AC vs MF5.2 lateral
    longitudinal_png:  bytes           # AC vs MF5.2 longitudinal
    mu_vs_fz_png:      bytes           # peak μ vs Fz
    n_sweep_points:    int
    mf62_camber_png:   Optional[bytes] = None   # camber sensitivity + thrust
    mf62_lateral_png:  Optional[bytes] = None   # AC vs MF6.2 lateral (all Fz/γ)


def run_bench(p: ACTyreParams, plots: bool = True) -> BenchResult:
    """Run the full AC → Pacejka pipeline. All outputs in-memory.

    ``plots=False`` skips the (slow) comparison PNGs: the fits, and so every SVJ block,
    are identical; the PNG fields come back empty.
    """
    data  = sweep(p)
    fit_y = _fit_lat(data, p.FZ0)
    fit_x = _fit_long(data, p.FZ0)
    if not plots:
        return BenchResult(
            params=p, fit_lateral=fit_y, fit_longitudinal=fit_x,
            lateral_png=b"", longitudinal_png=b"", mu_vs_fz_png=b"",
            n_sweep_points=len(data["lateral"]) + len(data["longitudinal"]),
        )
    return BenchResult(
        params=p,
        fit_lateral=fit_y,
        fit_longitudinal=fit_x,
        lateral_png=plot_lateral_png(data, fit_y, p),
        longitudinal_png=plot_longitudinal_png(data, fit_x, p),
        mu_vs_fz_png=plot_mu_vs_fz_png(fit_y, fit_x, p),
        mf62_camber_png=plot_mf62_camber_png(fit_y, p),
        mf62_lateral_png=plot_mf62_lateral_png(data, fit_y, p),
        n_sweep_points=len(data["lateral"]) + len(data["longitudinal"]),
    )


# ─────────────────────────────────────────────────────────────────────────────
# 7.  SVJ payload builders  (MF 5.2  and  MF 6.2)
# ─────────────────────────────────────────────────────────────────────────────

def _metrics(fit: dict) -> dict:
    return {
        "r2":       round(fit["r2"], 5),
        "rmse_N":   round(fit["rmse_N"], 1),
        "n_points": fit["n_points"],
    }


def build_svj_pacejka_block(result: BenchResult) -> dict:
    """
    MF 5.2 block in SVJ schema format.
    Key path in the SVJ: tires.sets.<name>.pacejka_mf52
    (Also exposed via build_svj_pacejka_blocks for dual-model output.)
    """
    p = result.params
    return {
        "model": "MF52",
        "reference_load_N": round(float(p.FZ0), 1),          # Fz0 of the coefficients (spec 11.13.1)
        "lateral":      {**result.fit_lateral["params"]},
        "longitudinal": {**result.fit_longitudinal["params"]},
        "_source":       "virtual_bench (AC forward model → MF5.2 pure-slip fit)",
        "_metrics": {
            "lateral":      _metrics(result.fit_lateral),
            "longitudinal": _metrics(result.fit_longitudinal),
        },
        "_source_params": asdict(p),
        "_note": (
            "Pure-slip only (α or κ, not combined). "
            "Camber, horizontal/vertical shifts, and pressure terms are zero. "
            "See pacejka (MF62) for the extended block."
        ),
    }


def build_svj_mf62_block(result: BenchResult) -> dict:
    """
    MF 6.2 block in SVJ schema format.
    Key path in the SVJ: tires.sets.<name>.pacejka  (schema-standard key)

    Extra params beyond MF52 are derived from the AC forward-model parameters:
      pVy3 = pKy6 = −CAMBER_GAIN   (AC camber thrust: the vertical shift, and the camber stiffness
                                    that, being equal, cancels MF 6.2's horizontal camber shift)
      pKy4 = 2.0            (Fz-dependency of camber stiffness, standard default)
      All pressure (pPy*, pPx*), horizontal shift (pHy*, pHx*, pVx*), and
      camber-peak-D (pDy3, pDx3) terms are zero — AC uses a scalar multiplier.
      Combined-slip coefficients are representative defaults (not fitted).
    """
    p   = result.params
    lat = result.fit_lateral["params"]    # pCy1, pDy1, pDy2, pEy1, pEy2, pKy1, pKy2
    lon = result.fit_longitudinal["params"]  # pCx1, pDx1, pDx2, pEx1-4, pKx1-3

    lateral_mf62 = {
        # ── Core (fitted, same as MF52) ──────────────────────────────────────
        "pCy1":  lat["pCy1"],
        "pDy1":  lat["pDy1"],
        "pDy2":  lat["pDy2"],
        "pDy3":  0.0,                   # no camber reduction of peak D in AC
        "pEy1":  lat["pEy1"],
        "pEy2":  lat["pEy2"],
        "pEy3":  0.0,
        "pEy4":  0.0,
        "pEy5":  0.0,
        "pKy1":  lat["pKy1"],
        "pKy2":  lat["pKy2"],
        "pKy3":  0.0,                   # no camber effect on cornering stiffness
        "pKy4":  2.0,                   # Fz-shape of camber stiffness (standard)
        "pKy5":  0.0,
        "pKy6":  round(-p.CAMBER_GAIN, 5),   # camber stiffness per load; equal to pVy3, so the thrust is
        "pKy7":  0.0,                        # a plain additive shift as in AC (no horizontal shift left over)
        # ── Horizontal / vertical shifts ─────────────────────────────────────
        "pHy1":  0.0,
        "pHy2":  0.0,
        "pHy3":  0.0,
        "pVy1":  0.0,
        "pVy2":  0.0,
        "pVy3":  round(-p.CAMBER_GAIN, 5),  # AC camber thrust → MF62 Sv term
        "pVy4":  0.0,
        # ── Pressure (not in AC's simplified model) ───────────────────────────
        "pPy1":  0.0,
        "pPy2":  0.0,
    }

    longitudinal_mf62 = {
        # ── Core (fitted, same as MF52) ──────────────────────────────────────
        "pCx1":  lon["pCx1"],
        "pDx1":  lon["pDx1"],
        "pDx2":  lon["pDx2"],
        "pDx3":  0.0,                   # no camber effect on Fx peak
        "pEx1":  lon["pEx1"],
        "pEx2":  lon["pEx2"],
        "pEx3":  lon["pEx3"],
        "pEx4":  lon["pEx4"],
        "pKx1":  lon["pKx1"],
        "pKx2":  lon["pKx2"],
        "pKx3":  lon["pKx3"],
        # ── Horizontal / vertical shifts ─────────────────────────────────────
        "pHx1":  0.0,
        "pHx2":  0.0,
        "pVx1":  0.0,
        "pVx2":  0.0,
        # ── Pressure ─────────────────────────────────────────────────────────
        "pPx1":  0.0,
        "pPx2":  0.0,
        "pPx3":  0.0,
        "pPx4":  0.0,
    }

    # Representative combined-slip weights (not fitted; typical radial values).
    # rBx / rBy shape factors, rCx / rCy curvature, rHx / rHy peak shift,
    # rVy vertical shift under combined load.
    combined_mf62 = {
        "rBx1": 13.0, "rBx2": 9.0,  "rBx3": 0.0,
        "rCx1": 1.0,  "rHx1": 0.0,
        "rBy1":  9.0, "rBy2": 7.0,  "rBy3": 0.0,  "rBy4": 0.0,
        "rCy1":  1.0, "rHy1": 0.0,
        "rVy1":  0.0, "rVy2": 0.0,  "rVy3": 0.0,
        "rVy4": 12.0, "rVy5": 1.9,  "rVy6": 10.0,
    }

    return {
        "model":       "MF62",
        "reference_load_N": round(float(p.FZ0), 1),          # Fz0 of the coefficients (spec 11.13.1)
        "lateral":      lateral_mf62,
        "longitudinal": longitudinal_mf62,
        "combined":     combined_mf62,
        "_source":      "virtual_bench (AC forward model -> MF52 fit, extended to MF62)",
        "_metrics": {
            "lateral":      _metrics(result.fit_lateral),
            "longitudinal": _metrics(result.fit_longitudinal),
        },
        "_source_params": asdict(p),
        "_note": (
            "Lateral/longitudinal pure-slip coefficients fitted from synthetic sweep. "
            "pVy3 = pKy6 = -CAMBER_GAIN maps AC camber thrust (ISO signs: lean right pushes the tyre right). "
            "Pressure terms (pPy*, pPx*), horizontal shifts, and pDy3/pDx3 are zero "
            "because AC uses a scalar pressure multiplier without per-coefficient sensitivity. "
            "Combined-slip coefficients are typical radial-tyre defaults, not fitted."
        ),
    }


def build_svj_pacejka_blocks(result: BenchResult) -> tuple[dict, dict]:
    """
    Return (mf52_block, mf62_block) ready to embed in an SVJ tire set as:
        tire_set["pacejka"]      = mf62_block   # schema-standard key
        tire_set["pacejka_mf52"] = mf52_block   # pure-slip reference
    """
    return build_svj_pacejka_block(result), build_svj_mf62_block(result)


# ─────────────────────────────────────────────────────────────────────────────
# 8.  CLI for sanity tests
# ─────────────────────────────────────────────────────────────────────────────

if __name__ == "__main__":
    import sys
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("./tire_lab_out")
    out.mkdir(parents=True, exist_ok=True)
    res = run_bench(ACTyreParams())
    (out / "longitudinal.jpg").write_bytes(res.longitudinal_png)
    (out / "mu_vs_fz.jpg").write_bytes(res.mu_vs_fz_png)
    (out / "pacejka_fit.json").write_text(json.dumps(build_svj_pacejka_block(res), indent=2))
    print(f"lateral R2 = {res.fit_lateral['r2']:.4f}  longitudinal R2 = {res.fit_longitudinal['r2']:.4f}")
    print(f"outputs in {out}")
