#!/usr/bin/env python3
"""
Viper SD4 (Rotax 912 ULS 100 hp, DUC Hélices Flash-R / Swirl-3 1.73m 3-blade Inconel prop)
Interactive Takeoff, Climb, Cruise & Steady Flight Performance Calculator (v21)

Updates in v21:
- Added Mode 4: Steady Level Cruise Speed Solver — solves for exact equilibrium level-flight
  cruising speed (Thrust == Drag, RoC == 0 ft/min) at your chosen altitude AGL and throttle/power
  setting, plus shows a multi-throttle cruise performance table (65%, 75%, 85%, 95%, 100% WOT),
  endurance/specific range (NM/L), estimated MAP, RPM, KIAS, KTAS, and Ground Speed.
- Shifted DUC Static RPM / Blade Pitch menu to Option 5 and Reset Defaults to Option 6.
- Maintains DUC Flash-R / Swirl-3 (Ø 1.73 m) constant-speed-effect propeller model,
  Service Ceiling (100 ft/min) auto-cap in seg4, and PyInstaller/Nuitka APP_DIR support.
"""

import json
import math
import os
import sys
from pathlib import Path
from typing import Dict, Any, Tuple, List, Optional

# Resolve APP_DIR safely for normal Python, PyInstaller, and Nuitka
if getattr(sys, "frozen", False) or "__compiled__" in globals():
    APP_DIR = Path(sys.argv[0]).resolve().parent
else:
    APP_DIR = Path(__file__).resolve().parent

STATE_FILE = APP_DIR / "viper_sd4_state.json"

# Physical & Atmospheric Constants
G = 9.80665
RHO_0 = 1.225
T_0 = 288.15
P_0 = 1013.25
LAPSE_RATE = 0.0065
R_GAS = 287.058
FT_TO_M = 0.3048
M_TO_FT = 1.0 / FT_TO_M
KT_TO_MS = 0.514444444
MS_TO_KT = 1.0 / KT_TO_MS
MS_TO_FPM = 196.850394

# Viper SD4 Aircraft & Powerplant Reference Parameters (600 kg LSA/ULM baseline)
WING_AREA = 11.45          # m^2
WING_SPAN = 8.40           # m
AR = WING_SPAN ** 2 / WING_AREA
OSWALD_E = 0.78
K_INDUCED = 1.0 / (math.pi * AR * OSWALD_E)

CD0_CLEAN = 0.0315
CD0_TO_FLAP = 0.0445       # Takeoff flaps (15 deg)

CL_MAX_CLEAN = 1.48
CL_MAX_TO = 1.72           # Takeoff flaps
CL_GROUND = 0.45           # Ground roll attitude CL

# DUC Hélices Flash-R / Swirl-3 (Ø 1730 mm) Fixed Aerodynamic Constants
PROP_NAME = "DUC Flash-R / Swirl-3 (Ø 1.73 m)"
PROP_DIAM = 1.73           # m
RATED_POWER_W = 73549.9    # 100 hp (73.55 kW) at 5800 RPM
RATED_RPM = 5800.0
GEAR_RATIO = 2.43          # Rotax 912 ULS gearbox reduction

DEFAULT_STATE: Dict[str, Any] = {
    "elev_ft": 755.0,
    "oat_c": 20.0,
    "qnh_hpa": 1013.25,
    "surface": "tarmac",
    "slope_pct": 0.0,
    "headwind_kt": 0.0,
    "mass_kg": 600.0,
    # DUC Static RPM pitch setting
    "static_rpm": 5300.0,
    "pitch_label": "Standard All-Round Pitch",
    # Climb profile
    "cleanup_alt_ft": 200.0,
    "cleanup_ias_kt": 65.0,
    "climb_ias_kt": 75.0,
    "target_alt_ft": 15000.0,
    # Mode 2 (Circuit) defaults
    "turn_alt_ft": 400.0,
    "turn_bank_deg": 20.0,
    # Mode 3 (Steady Flight Point) defaults
    "steady_alt_ft": 15000.0,
    "steady_ias_kt": 75.0,
    "steady_throttle_pct": 100.0,
    # Mode 4 (Steady Level Cruise Speed Solver) defaults
    "cruise_alt_ft": 4500.0,
    "cruise_throttle_pct": 85.0,
}


def load_state() -> Dict[str, Any]:
    state = DEFAULT_STATE.copy()
    if STATE_FILE.exists():
        try:
            with open(STATE_FILE, "r", encoding="utf-8") as f:
                saved = json.load(f)
            if isinstance(saved, dict):
                state.update(saved)
        except Exception:
            pass
    return state


def save_state(state: Dict[str, Any]) -> None:
    try:
        with open(STATE_FILE, "w", encoding="utf-8") as f:
            json.dump(state, f, indent=2)
    except Exception as exc:
        print(f"[Warning: Could not save state to {STATE_FILE}: {exc}]")


def prompt_float(label: str, current: float, min_val: float = None, max_val: float = None) -> float:
    while True:
        raw = input(f"{label} [{current}]: ").strip()
        if raw == "":
            return float(current)
        try:
            val = float(raw)
            if min_val is not None and val < min_val:
                print(f"  Value must be >= {min_val}")
                continue
            if max_val is not None and val > max_val:
                print(f"  Value must be <= {max_val}")
                continue
            return val
        except ValueError:
            print("  Invalid number. Please try again.")


def prompt_choice(label: str, current: str, valid: List[str]) -> str:
    valid_lower = [v.lower() for v in valid]
    while True:
        raw = input(f"{label} [{current}]: ").strip().lower()
        if raw == "":
            return current
        if raw in valid_lower:
            return raw
        print(f"  Invalid choice. Options: {', '.join(valid)}")


def describe_duc_pitch(static_rpm: float) -> str:
    if static_rpm >= 5375.0:
        return "Climb / Short-Field Pitch"
    elif static_rpm >= 5225.0:
        return "Standard All-Round Pitch"
    else:
        return "Cruise / High-Speed Pitch"


def select_duc_static_rpm_menu(state: Dict[str, Any]) -> Dict[str, Any]:
    while True:
        print("==========================================================================")
        print(f" {PROP_NAME} — STATIC RPM / BLADE PITCH SELECTION")
        print("==========================================================================")
        print(f"  Current Static RPM : {state['static_rpm']:.0f} RPM ({state['pitch_label']})")
        print("--------------------------------------------------------------------------")
        print("  1) 5400 RPM — Climb / Short-Field Pitch (fine blade angle, max takeoff/climb)")
        print("  2) 5300 RPM — Standard Factory All-Round Pitch (recommended Viper SD4 baseline)")
        print("  3) 5150 RPM — Cruise / High-Speed Pitch (coarse blade angle, lower cruise RPM)")
        print("  4) Custom Static RPM (enter exact ground static full-throttle RPM: 4800-5650)")
        print("  0) Back to Main Menu")

        sub = input("Select static RPM option [0]: ").strip()
        if sub == "" or sub == "0":
            break
        elif sub == "1":
            state["static_rpm"] = 5400.0
            state["pitch_label"] = describe_duc_pitch(5400.0)
            save_state(state)
            print("  -> Set DUC static RPM to 5400 RPM (Climb / Short-Field Pitch).")
        elif sub == "2":
            state["static_rpm"] = 5300.0
            state["pitch_label"] = describe_duc_pitch(5300.0)
            save_state(state)
            print("  -> Set DUC static RPM to 5300 RPM (Standard All-Round Pitch).")
        elif sub == "3":
            state["static_rpm"] = 5150.0
            state["pitch_label"] = describe_duc_pitch(5150.0)
            save_state(state)
            print("  -> Set DUC static RPM to 5150 RPM (Cruise / High-Speed Pitch).")
        elif sub == "4":
            rpm_val = prompt_float("Enter DUC static full-throttle RPM (4800-5650)", state["static_rpm"], min_val=4800.0, max_val=5650.0)
            state["static_rpm"] = rpm_val
            state["pitch_label"] = describe_duc_pitch(rpm_val)
            save_state(state)
            print(f"  -> Set DUC static RPM to {rpm_val:.0f} RPM ({state['pitch_label']}).")
        else:
            print("  Invalid option. Please enter 0, 1, 2, 3, or 4.")

    return state


def atmosphere(alt_ft: float, oat_sea_c: float, qnh_hpa: float, field_elev_ft: float) -> Tuple[float, float, float, float]:
    """
    Computes air density (kg/m^3), ambient temperature (K), static pressure (hPa),
    and density altitude (ft) at a given geometric altitude (ft MSL).
    """
    alt_m = alt_ft * FT_TO_M
    elev_m = field_elev_ft * FT_TO_M

    # Pressure altitude from QNH
    press_alt_m = alt_m + (1013.25 - qnh_hpa) * 8.43
    p_hpa = P_0 * ((1.0 - (LAPSE_RATE * press_alt_m) / T_0) ** 5.25588)

    # Ambient temperature following standard lapse rate from field OAT
    t_field_k = oat_sea_c + 273.15
    t_k = max(180.0, t_field_k - LAPSE_RATE * (alt_m - elev_m))

    rho = (p_hpa * 100.0) / (R_GAS * t_k)

    # Density altitude calculation
    sigma = rho / RHO_0
    da_m = (T_0 / LAPSE_RATE) * (1.0 - (sigma ** (1.0 / 4.25588)))
    da_ft = da_m * M_TO_FT

    return rho, t_k, p_hpa, da_ft


def engine_and_prop(tas_ms: float, rho: float, static_rpm: float, throttle_frac: float = 1.0) -> Tuple[float, float, float]:
    """
    Models Rotax 912 ULS + DUC Hélices 3-blade ground-adjustable propeller (Flash-R / Swirl-3, Ø1730 mm).
    Features DUC's 'constant-speed effect' with pitch-sensitive RPM unloading:
    - Coarser pitch (lower static RPM) unloads slightly more as forward speed builds.
    - Finer pitch (higher static RPM) unloads less before approaching 5800 RPM redline.
    Returns (thrust_N, engine_rpm, fuel_flow_lph).
    """
    sigma = rho / RHO_0
    v_kt = tas_ms * MS_TO_KT

    # Pitch-dependent DUC constant-speed unloading:
    pitch_delta = 5300.0 - static_rpm
    max_unload = max(160.0, min(380.0, 260.0 + 0.35 * pitch_delta))
    unload_slope = max(1.30, min(2.50, 1.85 + 0.0022 * pitch_delta))

    rpm_unload = min(max_unload, unload_slope * v_kt)
    base_rpm = static_rpm + rpm_unload

    # Throttle scaling (cubic prop load curve)
    rpm = base_rpm * (throttle_frac ** 0.36)
    rpm = max(2000.0, min(5800.0, rpm))

    # Normally aspirated power lapse with air density
    density_factor = max(0.0, (sigma - 0.12) / 0.88)
    rpm_factor = (rpm / RATED_RPM) ** 1.05
    shaft_power_w = RATED_POWER_W * density_factor * rpm_factor * throttle_frac

    # DUC Flash-R / Swirl-3 efficiency curve (broad efficiency plateau up to ~0.83)
    prop_rps = (rpm / GEAR_RATIO) / 60.0
    adv_ratio = tas_ms / max(0.1, prop_rps * PROP_DIAM)

    if tas_ms < 2.0:
        disk_area = math.pi * (PROP_DIAM / 2.0) ** 2
        thrust_n = 2.04 * (shaft_power_w ** (2.0 / 3.0)) * ((rho * disk_area) ** (1.0 / 3.0))
    else:
        eta_p = 0.28 + 1.18 * adv_ratio - 0.60 * (adv_ratio ** 2)
        eta_p = max(0.32, min(0.83, eta_p))
        thrust_n = (eta_p * shaft_power_w) / tas_ms

    # Fuel burn estimate (L/hr) for Rotax 912 ULS
    power_hp = shaft_power_w / 745.7
    sfc_l_per_hph = 0.275
    fuel_lph = max(4.5, power_hp * sfc_l_per_hph)

    return thrust_n, rpm, fuel_lph


def aero_drag(ias_ms: float, mass_kg: float, flaps_to: bool = True, load_factor: float = 1.0) -> Tuple[float, float]:
    """
    Computes total aerodynamic drag (N) and lift coefficient CL at given IAS (m/s).
    """
    q = 0.5 * RHO_0 * (ias_ms ** 2)
    weight_n = mass_kg * G * load_factor
    cl = weight_n / max(1.0, q * WING_AREA)
    cd0 = CD0_TO_FLAP if flaps_to else CD0_CLEAN
    cd = cd0 + K_INDUCED * (cl ** 2)
    drag_n = q * WING_AREA * cd
    return drag_n, cl


def rolling_resistance_coeff(surface: str) -> float:
    mapping = {
        "tarmac": 0.025,
        "dry_grass": 0.055,
        "wet_grass": 0.085,
    }
    return mapping.get(surface, 0.025)


def stall_speed_ias_kt(mass_kg: float, flaps_to: bool = True, load_factor: float = 1.0) -> float:
    cl_max = CL_MAX_TO if flaps_to else CL_MAX_CLEAN
    v_s_ms = math.sqrt((2.0 * mass_kg * G * load_factor) / (RHO_0 * WING_AREA * cl_max))
    return v_s_ms * MS_TO_KT


def solve_level_cruise_ias_kt(
    rho: float,
    mass_kg: float,
    static_rpm: float,
    throttle_frac: float,
) -> Optional[float]:
    """
    Finds the high-speed equilibrium level-flight speed (KIAS) where Thrust == Drag
    for clean configuration at given air density and throttle setting.
    Returns None if level flight cannot be sustained at that throttle/altitude.
    """
    sigma = rho / RHO_0
    sqrt_sigma = math.sqrt(sigma)
    vs_clean = stall_speed_ias_kt(mass_kg, flaps_to=False)

    # Scan IAS from stall speed up to 160 KIAS in 0.5 kt steps to locate the high-speed root
    best_root: Optional[float] = None
    prev_ias = vs_clean
    prev_tas = (prev_ias * KT_TO_MS) / sqrt_sigma
    t_prev, _, _ = engine_and_prop(prev_tas, rho, static_rpm, throttle_frac)
    d_prev, _ = aero_drag(prev_ias * KT_TO_MS, mass_kg, flaps_to=False)
    diff_prev = t_prev - d_prev

    ias = vs_clean + 0.5
    while ias <= 165.0:
        tas = (ias * KT_TO_MS) / sqrt_sigma
        t_curr, _, _ = engine_and_prop(tas, rho, static_rpm, throttle_frac)
        d_curr, _ = aero_drag(ias * KT_TO_MS, mass_kg, flaps_to=False)
        diff_curr = t_curr - d_curr

        # Crossing from positive excess thrust to negative excess thrust (stable cruise root)
        if diff_prev >= 0.0 and diff_curr <= 0.0:
            # Bisection refinement between prev_ias and ias
            lo, hi = prev_ias, ias
            for _ in range(25):
                mid = 0.5 * (lo + hi)
                mid_tas = (mid * KT_TO_MS) / sqrt_sigma
                tm, _, _ = engine_and_prop(mid_tas, rho, static_rpm, throttle_frac)
                dm, _ = aero_drag(mid * KT_TO_MS, mass_kg, flaps_to=False)
                if tm - dm >= 0.0:
                    lo = mid
                else:
                    hi = mid
            best_root = 0.5 * (lo + hi)

        prev_ias = ias
        diff_prev = diff_curr
        ias += 0.5

    return best_root


def run_level_cruise_solver(state: Dict[str, Any]) -> None:
    print("--- Steady Level Cruise Speed Solver Inputs ---")
    alt_agl_ft = prompt_float("Cruise Altitude AGL (ft, >= 0)", state["cruise_alt_ft"], min_val=0.0, max_val=25000.0)
    throttle_pct = prompt_float("Cruise Throttle setting (%, 40-100)", state["cruise_throttle_pct"], min_val=40.0, max_val=100.0)

    state["cruise_alt_ft"] = alt_agl_ft
    state["cruise_throttle_pct"] = throttle_pct
    save_state(state)

    elev_ft = state["elev_ft"]
    oat_c = state["oat_c"]
    qnh_hpa = state["qnh_hpa"]
    headwind_kt = state["headwind_kt"]
    headwind_ms = headwind_kt * KT_TO_MS
    mass_kg = state["mass_kg"]
    static_rpm = state["static_rpm"]

    rho, t_k, p_hpa, da_ft = atmosphere(elev_ft + alt_agl_ft, oat_c, qnh_hpa, elev_ft)
    sigma = rho / RHO_0
    sqrt_sigma = math.sqrt(sigma)
    vs_clean = stall_speed_ias_kt(mass_kg, flaps_to=False)

    print(f"=== STEADY LEVEL CRUISE ({alt_agl_ft:.0f} ft AGL | {elev_ft + alt_agl_ft:.0f} ft MSL | DA: {da_ft:.0f} ft) ===")
    print(f"  Propeller            : {PROP_NAME} | Static: {static_rpm:.0f} RPM ({state['pitch_label']})")
    print(f"  Ambient Temp / Press : {t_k - 273.15:+.1f} C | {p_hpa:.1f} hPa | Sigma: {sigma:.3f} | Wind: {headwind_kt:+.0f} kt head")

    eq_ias_kt = solve_level_cruise_ias_kt(rho, mass_kg, static_rpm, throttle_pct / 100.0)

    if eq_ias_kt is None:
        print(f"  [!] Level flight cannot be sustained at {throttle_pct:.0f}% throttle at {alt_agl_ft:.0f} ft AGL (DA: {da_ft:.0f} ft).")
        print("      Try increasing throttle setting or lowering cruise altitude.")
    else:
        ias_ms = eq_ias_kt * KT_TO_MS
        tas_ms = ias_ms / sqrt_sigma
        tas_kt = tas_ms * MS_TO_KT
        gs_ms = max(0.0, tas_ms - headwind_ms)
        gs_kt = gs_ms * MS_TO_KT

        thrust_n, rpm, fuel_lph = engine_and_prop(tas_ms, rho, static_rpm, throttle_pct / 100.0)
        drag_n, cl = aero_drag(ias_ms, mass_kg, flaps_to=False)
        p_inhg = p_hpa * 0.02953
        map_inhg = p_inhg * (0.35 + 0.62 * (throttle_pct / 100.0))
        nm_per_l = gs_kt / fuel_lph if fuel_lph > 0 else 0.0
        l_per_100km = (fuel_lph / max(1.0, gs_kt * 1.852)) * 100.0

        print(f"--- Target Setting ({throttle_pct:.0f}% Throttle) Equilibrium ---")
        print(f"  Cruising Speeds      : {eq_ias_kt:.1f} KIAS | {tas_kt:.1f} KTAS | {gs_kt:.1f} kt GS ({gs_kt*1.852:.0f} km/h GS)")
        print(f"  Stall Margin         : +{eq_ias_kt - vs_clean:.1f} KIAS above clean stall ({vs_clean:.1f} KIAS)")
        print(f"  Engine & Prop        : {rpm:.0f} RPM | Est. MAP: {map_inhg:.1f} inHg")
        print(f"  Equilibrium Forces   : Thrust {thrust_n:.0f} N == Drag {drag_n:.0f} N (CL: {cl:.2f} | L/D: {(mass_kg*G)/drag_n:.1f})")
        print(f"  Fuel & Range         : {fuel_lph:.1f} L/h | {nm_per_l:.2f} NM/L ({l_per_100km:.1f} L/100 km ground)")

        # Sync Mode 3 steady flight point to this exact level cruise state
        state["steady_alt_ft"] = float(round(alt_agl_ft, 1))
        state["steady_ias_kt"] = float(round(eq_ias_kt, 1))
        state["steady_throttle_pct"] = float(throttle_pct)
        save_state(state)

    # Multi-throttle cruise schedule table at this altitude
    print(f"--- Cruise Schedule Table at {alt_agl_ft:.0f} ft AGL (DA: {da_ft:.0f} ft) ---")
    print("  Throttle |   RPM  |  MAP  |  KIAS |  KTAS |   GS  |  Fuel  | Specific Range")
    print("  ---------+--------+-------+-------+-------+-------+--------+---------------")
    for thr in [65.0, 75.0, 85.0, 95.0, 100.0]:
        r_ias = solve_level_cruise_ias_kt(rho, mass_kg, static_rpm, thr / 100.0)
        if r_ias is None:
            print(f"    {thr:5.0f}% |   ---  |  ---  |  ---  |  ---  |  ---  |   ---  | Cannot hold alt")
        else:
            r_tas_ms = (r_ias * KT_TO_MS) / sqrt_sigma
            r_tas_kt = r_tas_ms * MS_TO_KT
            r_gs_kt = max(0.0, r_tas_kt - headwind_kt)
            _, r_rpm, r_fuel = engine_and_prop(r_tas_ms, rho, static_rpm, thr / 100.0)
            r_map = (p_hpa * 0.02953) * (0.35 + 0.62 * (thr / 100.0))
            r_nm_l = r_gs_kt / r_fuel
            print(f"    {thr:5.0f}% | {r_rpm:6.0f} | {r_map:5.1f} | {r_ias:5.1f} | {r_tas_kt:5.1f} | {r_gs_kt:5.1f} | {r_fuel:4.1f} L | {r_nm_l:5.2f} NM/L")


def run_takeoff_and_climb(state: Dict[str, Any], circuit_mode: bool = False) -> None:
    elev_ft = state["elev_ft"]
    oat_c = state["oat_c"]
    qnh_hpa = state["qnh_hpa"]
    surface = state["surface"]
    slope_frac = state["slope_pct"] / 100.0
    headwind_ms = state["headwind_kt"] * KT_TO_MS
    mass_kg = state["mass_kg"]
    static_rpm = state["static_rpm"]
    cleanup_alt_ft = state["cleanup_alt_ft"]
    cleanup_ias_kt = state["cleanup_ias_kt"]
    climb_ias_kt = state["climb_ias_kt"]
    target_alt_ft = state["target_alt_ft"]

    rho_field, _, _, field_da_ft = atmosphere(elev_ft, oat_c, qnh_hpa, elev_ft)
    sigma_field = rho_field / RHO_0
    tas_factor_field = 1.0 / math.sqrt(sigma_field)

    vs_to_kt = stall_speed_ias_kt(mass_kg, flaps_to=True)
    v_lof_ias_kt = max(50.0, 1.12 * vs_to_kt)
    v_50_ias_kt = max(v_lof_ias_kt + 4.0, 1.22 * vs_to_kt)

    # Segment 1: Ground Roll (numerical time integration)
    mu = rolling_resistance_coeff(surface)
    dt = 0.1
    v_ias_ms = 0.0
    dist_seg1 = 0.0
    t_seg1 = 0.0
    rpm_lof = static_rpm

    while v_ias_ms * MS_TO_KT < v_lof_ias_kt:
        v_tas_ms = v_ias_ms * tas_factor_field
        v_gnd_ms = max(0.0, v_tas_ms - headwind_ms)
        thrust_n, rpm_lof, _ = engine_and_prop(v_tas_ms, rho_field, static_rpm, 1.0)

        q = 0.5 * RHO_0 * (v_ias_ms ** 2)
        lift_n = q * WING_AREA * CL_GROUND
        drag_n = q * WING_AREA * (CD0_TO_FLAP + K_INDUCED * (CL_GROUND ** 2))
        normal_n = max(0.0, mass_kg * G - lift_n)

        net_force = thrust_n - drag_n - mu * normal_n - mass_kg * G * slope_frac
        accel = max(0.15, net_force / mass_kg)

        v_tas_next = v_tas_ms + accel * dt
        v_ias_ms = v_tas_next / tas_factor_field
        dist_seg1 += v_gnd_ms * dt
        t_seg1 += dt

    # Segment 2: Liftoff to 50 ft AGL Obstacle
    h_50_m = 50.0 * FT_TO_M
    v_avg_seg2_ias_ms = 0.5 * (v_lof_ias_kt + v_50_ias_kt) * KT_TO_MS
    v_avg_seg2_tas_ms = v_avg_seg2_ias_ms * tas_factor_field
    v_end_seg2_ias_ms = v_50_ias_kt * KT_TO_MS
    v_end_seg2_tas_ms = v_end_seg2_ias_ms * tas_factor_field

    thrust_50, rpm_50, _ = engine_and_prop(v_end_seg2_tas_ms, rho_field, static_rpm, 1.0)
    drag_50, _ = aero_drag(v_end_seg2_ias_ms, mass_kg, flaps_to=True)

    dv2_seg2 = (v_end_seg2_tas_ms ** 2) - ((v_lof_ias_kt * KT_TO_MS * tas_factor_field) ** 2)
    h_energy_seg2 = h_50_m + dv2_seg2 / (2.0 * G)

    sin_gamma_50 = max(0.005, (thrust_50 - drag_50) / (mass_kg * G))
    roc_50_ms = v_end_seg2_tas_ms * sin_gamma_50
    roc_50_fpm = roc_50_ms * MS_TO_FPM
    v_gnd_50_ms = max(1.0, v_end_seg2_tas_ms - headwind_ms)
    grad_50_pct = (roc_50_ms / v_gnd_50_ms) * 100.0

    thrust_avg2, _, _ = engine_and_prop(v_avg_seg2_tas_ms, rho_field, static_rpm, 1.0)
    drag_avg2, _ = aero_drag(v_avg_seg2_ias_ms, mass_kg, flaps_to=True)
    avg_roc_seg2_ms = max(0.2, ((thrust_avg2 - drag_avg2) * v_avg_seg2_tas_ms) / (mass_kg * G) * (h_50_m / h_energy_seg2))
    t_seg2 = h_50_m / avg_roc_seg2_ms
    dist_seg2 = max(1.0, (v_avg_seg2_tas_ms - headwind_ms)) * t_seg2

    # Segment 3: 50 ft AGL to Cleanup Altitude
    h_seg3_m = max(0.0, (cleanup_alt_ft - 50.0) * FT_TO_M)
    v_end_seg3_ias_ms = cleanup_ias_kt * KT_TO_MS
    v_end_seg3_tas_ms = v_end_seg3_ias_ms * tas_factor_field
    v_avg_seg3_ias_ms = 0.5 * (v_50_ias_kt + cleanup_ias_kt) * KT_TO_MS
    v_avg_seg3_tas_ms = v_avg_seg3_ias_ms * tas_factor_field

    thrust_clean_pt, rpm_clean_pt, _ = engine_and_prop(v_end_seg3_tas_ms, rho_field, static_rpm, 1.0)
    drag_clean_pt, _ = aero_drag(v_end_seg3_ias_ms, mass_kg, flaps_to=False)
    sin_gamma_clean_pt = max(0.005, (thrust_clean_pt - drag_clean_pt) / (mass_kg * G))
    roc_clean_pt_ms = v_end_seg3_tas_ms * sin_gamma_clean_pt
    roc_clean_pt_fpm = roc_clean_pt_ms * MS_TO_FPM
    v_gnd_clean_pt_ms = max(1.0, v_end_seg3_tas_ms - headwind_ms)
    grad_clean_pt_pct = (roc_clean_pt_ms / v_gnd_clean_pt_ms) * 100.0

    dv2_seg3 = max(0.0, (v_end_seg3_tas_ms ** 2) - (v_end_seg2_tas_ms ** 2))
    h_energy_seg3 = h_seg3_m + dv2_seg3 / (2.0 * G)

    thrust_avg3, _, _ = engine_and_prop(v_avg_seg3_tas_ms, rho_field, static_rpm, 1.0)
    drag_avg3, _ = aero_drag(v_avg_seg3_ias_ms, mass_kg, flaps_to=True)
    sep_avg3 = max(0.2, ((thrust_avg3 - drag_avg3) * v_avg_seg3_tas_ms) / (mass_kg * G))
    t_seg3 = h_energy_seg3 / sep_avg3 if h_seg3_m > 0 else 0.0
    dist_seg3 = max(1.0, (v_avg_seg3_tas_ms - headwind_ms)) * t_seg3

    # Cumulative milestones up to cleanup altitude
    dist_to_50 = dist_seg1 + dist_seg2
    t_to_50 = t_seg1 + t_seg2
    easa_125_m = dist_to_50 * 1.25

    dist_to_clean = dist_to_50 + dist_seg3
    t_to_clean = t_to_50 + t_seg3

    # Segment 4: Multi-step Clean Climb from cleanup_alt_ft to target_alt_ft
    # Auto-caps at Service Ceiling (instantaneous RoC <= 100 ft/min)
    step_ft = 100.0
    curr_alt_ft = cleanup_alt_ft
    dist_seg4 = 0.0
    t_seg4 = 0.0
    service_ceiling_capped = False
    max_reached_alt_ft = cleanup_alt_ft

    v_climb_ias_ms = climb_ias_kt * KT_TO_MS
    drag_climb_n, _ = aero_drag(v_climb_ias_ms, mass_kg, flaps_to=False)

    # Acceleration energy penalty from cleanup_ias_kt -> climb_ias_kt
    rho_cleanup, _, _, _ = atmosphere(elev_ft + cleanup_alt_ft, oat_c, qnh_hpa, elev_ft)
    v_start_tas = (cleanup_ias_kt * KT_TO_MS) / math.sqrt(rho_cleanup / RHO_0)
    v_climb_tas_init = v_climb_ias_ms / math.sqrt(rho_cleanup / RHO_0)
    energy_alt_penalty_m = max(0.0, ((v_climb_tas_init ** 2) - (v_start_tas ** 2)) / (2.0 * G))
    energy_alt_penalty_ft = energy_alt_penalty_m * M_TO_FT

    thrust_init, rpm_init, _ = engine_and_prop(v_climb_tas_init, rho_cleanup, static_rpm, 1.0)
    roc_init_ms = max(0.2, ((thrust_init - drag_climb_n) * v_climb_tas_init) / (mass_kg * G))
    t_accel = energy_alt_penalty_m / roc_init_ms
    dist_accel = max(1.0, v_climb_tas_init - headwind_ms) * t_accel

    while curr_alt_ft < target_alt_ft - 1e-6:
        dh_ft = min(step_ft, target_alt_ft - curr_alt_ft)
        mid_alt_ft = curr_alt_ft + 0.5 * dh_ft
        rho_mid, _, _, _ = atmosphere(elev_ft + mid_alt_ft, oat_c, qnh_hpa, elev_ft)
        v_tas_mid = v_climb_ias_ms / math.sqrt(rho_mid / RHO_0)
        thrust_mid, _, _ = engine_and_prop(v_tas_mid, rho_mid, static_rpm, 1.0)

        roc_mid_ms = ((thrust_mid - drag_climb_n) * v_tas_mid) / (mass_kg * G)
        roc_mid_fpm = roc_mid_ms * MS_TO_FPM

        if roc_mid_fpm < 100.0:
            service_ceiling_capped = True
            break

        dt_step = (dh_ft * FT_TO_M) / roc_mid_ms
        t_seg4 += dt_step
        dist_seg4 += max(1.0, v_tas_mid - headwind_ms) * dt_step
        curr_alt_ft += dh_ft
        max_reached_alt_ft = curr_alt_ft

    t_seg4_total = t_seg4 + t_accel
    dist_seg4_total = dist_seg4 + dist_accel
    alt_gained_seg4_m = max(0.0, (max_reached_alt_ft - cleanup_alt_ft) * FT_TO_M)

    avg_roc_seg4_fpm = ((alt_gained_seg4_m / t_seg4_total) * MS_TO_FPM) if t_seg4_total > 0 else 0.0
    avg_grad_seg4_pct = ((alt_gained_seg4_m / dist_seg4_total) * 100.0) if dist_seg4_total > 0 else 0.0

    # Steady climb evaluation at the final reached altitude
    rho_top, _, _, da_top_ft = atmosphere(elev_ft + max_reached_alt_ft, oat_c, qnh_hpa, elev_ft)
    v_tas_top = v_climb_ias_ms / math.sqrt(rho_top / RHO_0)
    thrust_top, rpm_top, _ = engine_and_prop(v_tas_top, rho_top, static_rpm, 1.0)
    roc_top_ms = ((thrust_top - drag_climb_n) * v_tas_top) / (mass_kg * G)
    roc_top_fpm = roc_top_ms * MS_TO_FPM
    air_grad_top_pct = (roc_top_ms / max(1.0, v_tas_top)) * 100.0
    gnd_grad_top_pct = (roc_top_ms / max(1.0, v_tas_top - headwind_ms)) * 100.0

    dist_to_top = dist_to_clean + dist_seg4_total
    t_to_top = t_to_clean + t_seg4_total

    mode_title = "CIRCUIT DEPARTURE RESULTS" if circuit_mode else "STRAIGHT-OUT RESULTS"
    print(f"=== {mode_title} (Field DA: {field_da_ft:.0f} ft | {PROP_NAME} @ {static_rpm:.0f} Static RPM) ===")
    print(f"  seg1_ground_roll               : {dist_seg1:6.0f} m | {t_seg1:6.1f} s | RoC:     +0 ft/min | Grad:  +0.0% | RPM: {rpm_lof:.0f}")
    print(f"  seg2_liftoff_to_50ft           : {dist_seg2:6.0f} m | {t_seg2:6.1f} s | RoC: {roc_50_fpm:+6.0f} ft/min | Grad: {grad_50_pct:+5.1f}% | RPM: {rpm_50:.0f}")
    print(f"  seg3_50ft_to_{cleanup_alt_ft:.0f}ft             : {dist_seg3:6.0f} m | {t_seg3:6.1f} s | RoC: {roc_clean_pt_fpm:+6.0f} ft/min | Grad: {grad_clean_pt_pct:+5.1f}% | RPM: {rpm_clean_pt:.0f}")

    seg4_label = f"seg4_{cleanup_alt_ft:.0f}ft_to_{max_reached_alt_ft:.0f}ft_clean"
    print(f"  {seg4_label:<30} : {dist_seg4_total:6.0f} m | {t_seg4_total:6.1f} s | Avg RoC: {avg_roc_seg4_fpm:+6.0f} ft/min | Avg Grad: {avg_grad_seg4_pct:+5.1f}% | RPM: {rpm_top:.0f}")
    print(f"   -> Accel Cost ({cleanup_ias_kt:.0f}->{climb_ias_kt:.0f} KIAS)   : + {dist_accel:4.0f} m | +{t_accel:5.1f} s | Energy Alt Penalty: +{energy_alt_penalty_ft:.1f} ft")

    if service_ceiling_capped:
        print(f"  [!] Climb auto-capped at Service Ceiling (~100 ft/min RoC): {max_reached_alt_ft:.0f} ft AGL (DA: {da_top_ft:.0f} ft) — target {target_alt_ft:.0f} ft AGL exceeds service ceiling.")

    if circuit_mode:
        bank_rad = math.radians(state["turn_bank_deg"])
        n_turn = 1.0 / max(0.2, math.cos(bank_rad))
        rho_turn, _, _, _ = atmosphere(elev_ft + state["turn_alt_ft"], oat_c, qnh_hpa, elev_ft)
        v_turn_tas = v_climb_ias_ms / math.sqrt(rho_turn / RHO_0)
        turn_radius_m = (v_turn_tas ** 2) / (G * math.tan(bank_rad))
        turn_arc_m = 0.5 * math.pi * turn_radius_m
        drag_turn_n, _ = aero_drag(v_climb_ias_ms, mass_kg, flaps_to=False, load_factor=n_turn)
        thrust_turn_n, _, _ = engine_and_prop(v_turn_tas, rho_turn, static_rpm, 1.0)
        roc_turn_fpm = (((thrust_turn_n - drag_turn_n) * v_turn_tas) / (mass_kg * G)) * MS_TO_FPM
        print(f"  [90-deg Turn @ {state['turn_alt_ft']:.0f} ft AGL, {state['turn_bank_deg']:.0f} deg bank]: Radius {turn_radius_m:.0f} m | Arc {turn_arc_m:.0f} m | Turn RoC: {roc_turn_fpm:+.0f} ft/min")

    print("--- Cumulative Milestones (Terminal Instantaneous <=200 ft; Segment Avg Above) ---")
    print(f"  50 ft AGL Obstacle             : {dist_to_50:6.0f} m | {t_to_50:6.1f} s | RoC: {roc_50_fpm:+6.0f} ft/min | Grad: {grad_50_pct:+5.1f}% | RPM: {rpm_50:.0f} (EASA 1.25x: {easa_125_m:.0f} m)")
    print(f"  {cleanup_alt_ft:.0f} ft AGL (Flaps->0 @ {cleanup_ias_kt:.0f}kt)   : {dist_to_clean:6.0f} m | {t_to_clean:6.1f} s | RoC: {roc_clean_pt_fpm:+6.0f} ft/min | Grad: {grad_clean_pt_pct:+5.1f}% | RPM: {rpm_clean_pt:.0f}")
    top_suffix = " [Service Ceiling]" if service_ceiling_capped else ""
    print(f"  {max_reached_alt_ft:.0f} ft AGL ({climb_ias_kt:.1f} KIAS)       : {dist_to_top:6.0f} m | {t_to_top:6.1f} s | Avg RoC: {avg_roc_seg4_fpm:+6.0f} ft/min | Avg Grad: {avg_grad_seg4_pct:+5.1f}% | RPM: {rpm_top:.0f}{top_suffix}")
    print(f"  Steady Climb at {max_reached_alt_ft:.0f} ft AGL  : RoC: {roc_top_fpm:+6.0f} ft/min | Ground Grad: {gnd_grad_top_pct:+5.1f}% (Air Grad: {air_grad_top_pct:+5.1f}%) | RPM: {rpm_top:.0f} | DA: {da_top_ft:.0f} ft")

    # Sync Mode 3 defaults to this top steady climb point
    state["steady_alt_ft"] = float(round(max_reached_alt_ft, 1))
    state["steady_ias_kt"] = float(climb_ias_kt)
    state["steady_throttle_pct"] = 100.0
    save_state(state)
    print("  [Mode 3 defaults synced to this steady climb point]")


def run_steady_flight(state: Dict[str, Any]) -> None:
    print("--- Steady Flight Point Inputs ---")
    alt_agl_ft = prompt_float("Altitude AGL (ft, >= 0)", state["steady_alt_ft"], min_val=0.0, max_val=30000.0)
    ias_kt = prompt_float("Indicated Airspeed (KIAS, >= 45)", state["steady_ias_kt"], min_val=45.0, max_val=150.0)
    throttle_pct = prompt_float("Throttle setting (%, 20-100)", state["steady_throttle_pct"], min_val=20.0, max_val=100.0)

    state["steady_alt_ft"] = alt_agl_ft
    state["steady_ias_kt"] = ias_kt
    state["steady_throttle_pct"] = throttle_pct
    save_state(state)

    elev_ft = state["elev_ft"]
    oat_c = state["oat_c"]
    qnh_hpa = state["qnh_hpa"]
    headwind_ms = state["headwind_kt"] * KT_TO_MS
    mass_kg = state["mass_kg"]
    static_rpm = state["static_rpm"]

    rho, t_k, p_hpa, da_ft = atmosphere(elev_ft + alt_agl_ft, oat_c, qnh_hpa, elev_ft)
    sigma = rho / RHO_0
    ias_ms = ias_kt * KT_TO_MS
    tas_ms = ias_ms / math.sqrt(sigma)
    tas_kt = tas_ms * MS_TO_KT
    gs_ms = max(0.0, tas_ms - headwind_ms)
    gs_kt = gs_ms * MS_TO_KT

    thrust_n, rpm, fuel_lph = engine_and_prop(tas_ms, rho, static_rpm, throttle_pct / 100.0)
    drag_n, cl = aero_drag(ias_ms, mass_kg, flaps_to=False)
    vs_clean = stall_speed_ias_kt(mass_kg, flaps_to=False)

    excess_thrust_n = thrust_n - drag_n
    roc_ms = (excess_thrust_n * tas_ms) / (mass_kg * G)
    roc_fpm = roc_ms * MS_TO_FPM
    air_grad_pct = (roc_ms / max(1.0, tas_ms)) * 100.0
    gnd_grad_pct = (roc_ms / max(1.0, gs_ms)) * 100.0

    # Estimated Manifold Air Pressure (MAP inHg)
    p_inhg = p_hpa * 0.02953
    map_inhg = p_inhg * (0.35 + 0.62 * (throttle_pct / 100.0))

    print(f"=== STEADY FLIGHT POINT ({alt_agl_ft:.0f} ft AGL | {elev_ft + alt_agl_ft:.0f} ft MSL | DA: {da_ft:.0f} ft) ===")
    print(f"  Propeller            : {PROP_NAME} | Static: {static_rpm:.0f} RPM ({state['pitch_label']})")
    print(f"  Ambient Temp / Press : {t_k - 273.15:+.1f} C | {p_hpa:.1f} hPa | Sigma: {sigma:.3f}")
    print(f"  Speeds               : {ias_kt:.1f} KIAS | {tas_kt:.1f} KTAS | {gs_kt:.1f} kt GS (Clean Stall Vs: {vs_clean:.1f} KIAS)")
    print(f"  Powerplant           : {rpm:.0f} RPM | Est. MAP: {map_inhg:.1f} inHg | Fuel Flow: {fuel_lph:.1f} L/h")
    print(f"  Forces               : Thrust {thrust_n:.0f} N | Drag {drag_n:.0f} N | Excess {excess_thrust_n:+.0f} N (CL: {cl:.2f})")
    print(f"  Climb / Descent      : RoC {roc_fpm:+.0f} ft/min | Ground Grad {gnd_grad_pct:+.1f}% (Air Grad {air_grad_pct:+.1f}%)")


def gather_common_inputs(state: Dict[str, Any]) -> Dict[str, Any]:
    print("--- Airfield & Weather Inputs (Press Enter to keep saved value) ---")
    state["elev_ft"] = prompt_float("Airfield elevation (ft)", state["elev_ft"], min_val=-1000.0, max_val=15000.0)
    state["oat_c"] = prompt_float("Outside Air Temperature OAT (C)", state["oat_c"], min_val=-40.0, max_val=55.0)
    state["qnh_hpa"] = prompt_float("QNH altimeter setting (hPa)", state["qnh_hpa"], min_val=940.0, max_val=1060.0)
    state["surface"] = prompt_choice("Runway surface (tarmac/dry_grass/wet_grass)", state["surface"], ["tarmac", "dry_grass", "wet_grass"])
    state["slope_pct"] = prompt_float("Runway slope (+% uphill, -% downhill)", state["slope_pct"], min_val=-10.0, max_val=10.0)
    state["headwind_kt"] = prompt_float("Headwind component (+kt head, -kt tail)", state["headwind_kt"], min_val=-30.0, max_val=50.0)

    print(f"--- Aircraft & Climb Profile Inputs [{PROP_NAME}] ---")
    state["mass_kg"] = prompt_float("Takeoff mass (kg)", state["mass_kg"], min_val=350.0, max_val=750.0)
    rpm_val = prompt_float("DUC Static full-throttle RPM (4800-5650)", state["static_rpm"], min_val=4800.0, max_val=5650.0)
    state["static_rpm"] = rpm_val
    state["pitch_label"] = describe_duc_pitch(rpm_val)
    state["cleanup_alt_ft"] = prompt_float("Flap retraction / clean-up altitude (ft AGL, >= 50)", state["cleanup_alt_ft"], min_val=50.0, max_val=5000.0)
    state["cleanup_ias_kt"] = prompt_float("Flap retraction / clean-up speed at 200 ft (KIAS, >= 54)", state["cleanup_ias_kt"], min_val=54.0, max_val=110.0)
    state["climb_ias_kt"] = prompt_float("Target clean climb speed (KIAS)", state["climb_ias_kt"], min_val=55.0, max_val=120.0)
    state["target_alt_ft"] = prompt_float("Pattern/target altitude (ft AGL, >= 200)", state["target_alt_ft"], min_val=200.0, max_val=25000.0)

    save_state(state)
    return state


def main() -> None:
    state = load_state()
    state["pitch_label"] = describe_duc_pitch(state["static_rpm"])
    print("==========================================================================")
    print(f" Viper SD4 Performance Calculator v21 (Rotax 912 ULS / {PROP_NAME})")
    print(f" DUC Pitch  : {state['static_rpm']:.0f} Static RPM ({state['pitch_label']})")
    print(f" State file : {STATE_FILE}")
    print("==========================================================================")

    while True:
        print("Select calculation mode:")
        print("  1) Straight-Out Takeoff & Pattern Climb")
        print("  2) Circuit Departure (with 90-deg Turn)")
        print("  3) Steady Flight Point (Thrust, Drag, MAP, Climb & Fuel)")
        print("  4) Steady Level Cruise Speed Solver (Thrust == Drag Equilibrium)")
        print(f"  5) DUC Static RPM / Blade Pitch [{state['static_rpm']:.0f} RPM — {state['pitch_label']}]")
        print("  6) Reset all saved values to factory defaults")
        print("  0) Exit")
        choice = input("Enter choice [1]: ").strip()
        if choice == "":
            choice = "1"

        if choice == "0":
            print("Exiting.")
            break
        elif choice == "1":
            state = gather_common_inputs(state)
            run_takeoff_and_climb(state, circuit_mode=False)
        elif choice == "2":
            state = gather_common_inputs(state)
            print("--- Circuit Turn Inputs ---")
            state["turn_alt_ft"] = prompt_float("Turn initiation altitude (ft AGL, >= 200)", state["turn_alt_ft"], min_val=200.0, max_val=5000.0)
            state["turn_bank_deg"] = prompt_float("Bank angle in turn (deg, 5-45)", state["turn_bank_deg"], min_val=5.0, max_val=45.0)
            save_state(state)
            run_takeoff_and_climb(state, circuit_mode=True)
        elif choice == "3":
            run_steady_flight(state)
        elif choice == "4":
            run_level_cruise_solver(state)
        elif choice == "5":
            state = select_duc_static_rpm_menu(state)
        elif choice == "6":
            state = DEFAULT_STATE.copy()
            save_state(state)
            print("All saved values reset to factory defaults (DUC @ 5300 Static RPM).")
        else:
            print("Invalid choice. Please enter 0, 1, 2, 3, 4, 5, or 6.")


if __name__ == "__main__":
    main()
