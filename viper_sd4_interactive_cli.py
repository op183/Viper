import json
import math
import sys
from pathlib import Path

if getattr(sys, "frozen", False) or "__compiled__" in globals():
    APP_DIR = Path(sys.argv[0]).resolve().parent
else:
    APP_DIR = Path(__file__).resolve().parent

CONFIG_FILE = APP_DIR / "viper_sd4_state.json"

DEFAULT_STATE = {
    # Airfield & weather
    "elev_ft": 755.0,
    "oat_c": 20.0,
    "qnh_hpa": 1013.25,
    "surface": "tarmac",
    "slope_pct": 0.0,
    "headwind_kt": 0.0,
    "crosswind_kt": 0.0,
    # Aircraft & climb profile
    "mass_kg": 600.0,
    "static_rpm": 5200.0,
    "blade_pitch_deg": 24.2,
    "cleanup_alt_agl_ft": 200.0,
    "cleanup_kias": 65.0,
    "target_clean_kias": 75.0,
    "target_alt_agl_ft": 1000.0,
    # Circuit turn settings
    "turn_dir": "left",
    "turn_alt_agl_ft": 500.0,
    "bank_angle_deg": 20.0,
    # Steady flight point settings
    "flaps_pos": 0,
    "kias": 102.0,
    "rpm": 5050.0,
    "map_inhg": None,
    "da_input_mode": "da",
    "steady_alt_ft": 1755.0,
    "density_alt_ft": 0.0,
    "bank_deg_steady": 0.0,
}


def load_state() -> dict:
    state = DEFAULT_STATE.copy()
    if CONFIG_FILE.exists():
        try:
            with open(CONFIG_FILE, "r", encoding="utf-8") as f:
                saved = json.load(f)
            if isinstance(saved, dict):
                state.update(saved)
        except (OSError, json.JSONDecodeError):
            pass
    return state


def save_state(state: dict) -> None:
    try:
        with open(CONFIG_FILE, "w", encoding="utf-8") as f:
            json.dump(state, f, indent=2)
    except OSError:
        pass


def compute_density_altitude(alt_ft: float, oat_c: float, qnh_hpa: float) -> float:
    """Computes Density Altitude (ft) from indicated altitude/elevation (ft), OAT (C), and QNH (hPa)."""
    pa_ft = alt_ft + (1013.25 - qnh_hpa) * 30.0
    isa_temp_c = 15.0 - 1.98 * (pa_ft / 1000.0)
    return pa_ft + 118.8 * (oat_c - isa_temp_c)


def viper_sd4_performance(
    flaps_pos: int,
    kias: float,
    rpm: float,
    map_inhg: float | None = None,
    density_alt_ft: float = 0.0,
    mass_kg: float = 600.0,
    blade_pitch_deg: float = 24.2,
    bank_angle_deg: float = 0.0,
    headwind_kt: float = 0.0,
) -> dict:
    """
    Computes Thrust (N), Drag (N), Manifold Pressure (inHg), % Power,
    Rate of Climb (ft/min), Air & Ground Climb Gradients (%), True Airspeed (m/s),
    Groundspeed (m/s), and Fuel Burn (L/h) for the Tomark Viper SD4 RTC
    (Rotax 912 ULS 100 hp + DUC Flash-R 1.73m 3-blade, default 5200 static RPM).
    """
    rho0 = 1.225
    press_ratio = max((1.0 - 6.8756e-6 * density_alt_ft), 0.1) ** 5.2559
    sigma = max((1.0 - 6.8756e-6 * density_alt_ft), 0.1) ** 4.2559
    rho = rho0 * sigma
    p_amb_inhg = 29.92126 * press_ratio

    v_ias = max(kias * 0.514444, 0.1)
    v_tas = v_ias / math.sqrt(sigma)
    q = 0.5 * rho * (v_tas ** 2)

    polar_table = {
        0: (0.044, 0.74, 1.39),  # Flaps UP (0 deg)
        1: (0.053, 0.71, 1.60),  # Flaps 1 (15 deg)
        2: (0.072, 0.68, 1.80),  # Flaps 2 (30 deg)
        3: (0.096, 0.65, 1.92),  # Flaps 3 (40 deg)
    }
    if flaps_pos not in polar_table:
        raise ValueError("flaps_pos must be 0, 1, 2, or 3")

    cd0, e, cl_max = polar_table[flaps_pos]
    S, b = 10.45, 8.34
    AR = (b ** 2) / S
    weight_n = mass_kg * 9.80665

    load_factor = 1.0 / max(math.cos(math.radians(bank_angle_deg)), 0.2)
    cl = min((weight_n * load_factor) / (q * S), cl_max)
    cd = cd0 + (cl ** 2) / (math.pi * AR * e)
    drag_n = q * S * cd

    R = 0.865
    A_disk = math.pi * (R ** 2)
    r_ref = 0.615
    gear_ratio = 2.43
    B_blades = 3
    chord = 0.112
    span_eff = 0.58 * R

    prop_rpm = rpm / gear_ratio
    omega = (2.0 * math.pi * prop_rpm) / 60.0
    v_rot = omega * r_ref

    vi = 8.0
    q_blade = 0.0
    cl_blade = 0.0
    cd_blade = 0.0
    phi = 0.0
    thrust_be = 0.0

    for _ in range(15):
        v_axial = v_tas + vi
        phi = math.atan2(v_axial, v_rot)
        alpha_geom = blade_pitch_deg - math.degrees(phi)
        alpha_abs = alpha_geom + 3.2
        cl_linear = 0.090 * alpha_abs
        cl_blade = max(-0.4, min(1.42, 1.42 * math.tanh(cl_linear / 1.42)))
        cd_blade = 0.016 + 0.020 * (cl_blade ** 2)
        w_sq = (v_rot ** 2) + (v_axial ** 2)
        q_blade = 0.5 * rho * w_sq * B_blades * chord * span_eff
        thrust_be = max(
            q_blade * (cl_blade * math.cos(phi) - cd_blade * math.sin(phi)), 0.0
        )
        vi_new = (
            -v_tas + math.sqrt((v_tas ** 2) + (2.0 * thrust_be) / (rho * A_disk))
        ) / 2.0
        vi = 0.5 * vi + 0.5 * vi_new

    intake_drop_inhg = 1.6 + 0.8 * ((rpm / 5800.0) ** 1.5)
    map_wot_inhg = max(p_amb_inhg - intake_drop_inhg, 10.0)
    map_zero_power = 5.5
    rotax_wot_kw = (73.5 * ((rpm / 5800.0) ** 1.15)) * (
        sigma - (1.0 - sigma) / 7.55
    )

    f_tan = q_blade * (cl_blade * math.sin(phi) + cd_blade * math.cos(phi))
    req_kw = (f_tan * r_ref * omega) / 1000.0

    if map_inhg is not None:
        actual_map = max(10.0, min(map_inhg, map_wot_inhg))
        throttle_frac = (actual_map - map_zero_power) / (
            map_wot_inhg - map_zero_power
        )
        avail_kw = max(rotax_wot_kw * throttle_frac, 3.5)
        if req_kw > 0:
            thrust_be *= avail_kw / req_kw
        shaft_power_kw = avail_kw
    else:
        if req_kw >= rotax_wot_kw and req_kw > 0:
            thrust_be *= rotax_wot_kw / req_kw
            shaft_power_kw = rotax_wot_kw
            actual_map = map_wot_inhg
        else:
            shaft_power_kw = max(req_kw, 3.5)
            power_ratio = shaft_power_kw / max(rotax_wot_kw, 1.0)
            actual_map = map_zero_power + power_ratio * (
                map_wot_inhg - map_zero_power
            )

    excess_thrust_n = thrust_be - drag_n
    roc_ms = (excess_thrust_n * v_tas) / weight_n
    roc_fpm = roc_ms * 196.8504
    climb_grad_pct = (excess_thrust_n / weight_n) * 100.0

    v_hw_ms = headwind_kt * 0.514444
    v_gs_ms = max(v_tas - v_hw_ms, 1.0)
    ground_grad_pct = (roc_ms / v_gs_ms) * 100.0

    pct_power = (shaft_power_kw / 73.5) * 100.0
    bsfc = 0.250 if actual_map <= 25.5 and rpm <= 5100 else 0.270
    fuel_burn_lph = shaft_power_kw * (bsfc / 0.72)

    return {
        "map_inhg": round(actual_map, 1),
        "power_pct": round(pct_power, 0),
        "thrust_N": round(thrust_be, 1),
        "drag_N": round(drag_n, 1),
        "v_tas_ms": round(v_tas, 2),
        "v_gs_ms": round(v_gs_ms, 2),
        "roc_fpm": round(roc_fpm, 0),
        "climb_gradient_pct": round(climb_grad_pct, 1),
        "ground_gradient_pct": round(ground_grad_pct, 1),
        "fuel_burn_lph": round(fuel_burn_lph, 1),
    }


def _integrate_ground_roll(
    da_ft: float,
    sigma: float,
    rho: float,
    v_hw: float,
    surface: str,
    slope_pct: float,
    mass_kg: float,
    static_rpm: float,
    blade_pitch_deg: float,
) -> tuple[float, float]:
    """Helper to integrate ground roll distance (m) and time (s) from 0 to 54 KIAS."""
    mu_map = {"tarmac": 0.042, "dry_grass": 0.072, "wet_grass": 0.105}
    if surface not in mu_map:
        raise ValueError("surface must be 'tarmac', 'dry_grass', or 'wet_grass'")
    mu = mu_map[surface]

    S = 10.45
    weight_n = mass_kg * 9.80665
    v_lof_tas = (54.0 * 0.514444) / math.sqrt(sigma)
    v_lof_gs = max(v_lof_tas - v_hw, 1.0)

    dt = 0.05
    v_gs, s_ground, t_ground = 0.0, 0.0, 0.0

    while v_gs < v_lof_gs:
        v_tas = v_gs + v_hw
        kias = (v_tas * math.sqrt(sigma)) / 0.514444
        rpm = static_rpm + 130.0 * (kias / 54.0)
        perf = viper_sd4_performance(
            1, kias, rpm, None, da_ft, mass_kg, blade_pitch_deg
        )
        T = perf["thrust_N"] * 0.74

        q = 0.5 * rho * (v_tas ** 2)
        L = q * S * 0.42
        D = q * S * 0.070
        F_net = (
            T
            - D
            - mu * max(weight_n - L, 0.0)
            - weight_n * (slope_pct / 100.0)
        )
        a = max(F_net / mass_kg, 0.05)

        v_next = min(v_gs + a * dt, v_lof_gs)
        s_ground += 0.5 * (v_gs + v_next) * dt
        v_gs = v_next
        t_ground += dt

    return s_ground, t_ground


def _ground_gradient_pct(roc_fpm: float, v_gs_ms: float) -> float:
    """Computes effective ground-track climb gradient (%) = (vertical speed / groundspeed) * 100."""
    roc_ms = roc_fpm / 196.8504
    return round((roc_ms / max(v_gs_ms, 1.0)) * 100.0, 1)


def viper_sd4_takeoff_profile(
    elev_ft: float = 755.0,
    oat_c: float = 20.0,
    qnh_hpa: float = 1013.25,
    headwind_kt: float = 0.0,
    surface: str = "tarmac",
    slope_pct: float = 0.0,
    cleanup_alt_agl_ft: float = 200.0,
    cleanup_kias: float = 65.0,
    target_clean_kias: float = 75.0,
    target_alt_agl_ft: float = 1000.0,
    mass_kg: float = 600.0,
    static_rpm: float = 5200.0,
    blade_pitch_deg: float = 24.2,
) -> dict:
    """
    Computes straight-out takeoff and climb segment times (s), distances (m),
    Rate of Climb (ft/min), Climb Gradient (%), and calculated in-flight RPM
    from brake release up to target_alt_agl_ft, retracting Flaps 1 -> Clean (0 deg)
    at cleanup_alt_agl_ft (default 200 ft AGL) and cleanup_kias (default 65 KIAS),
    then accelerating to target_clean_kias (default 75.0 KIAS).
    """
    if cleanup_alt_agl_ft < 50.0:
        raise ValueError("cleanup_alt_agl_ft must be >= 50 ft AGL")
    if target_alt_agl_ft < cleanup_alt_agl_ft:
        raise ValueError("target_alt_agl_ft must be >= cleanup_alt_agl_ft")
    if cleanup_kias < 54.0:
        raise ValueError("cleanup_kias must be >= 54 KIAS (liftoff speed)")

    da_ft = compute_density_altitude(elev_ft, oat_c, qnh_hpa)
    sigma = max((1.0 - 6.8756e-6 * da_ft), 0.1) ** 4.2559
    rho = 1.225 * sigma
    v_hw = headwind_kt * 0.514444

    # 1. Ground Roll (0 -> 54 KIAS, Flaps 1)
    s_ground, t_ground = _integrate_ground_roll(
        da_ft, sigma, rho, v_hw, surface, slope_pct, mass_kg, static_rpm, blade_pitch_deg
    )
    rpm_liftoff = static_rpm + 130.0

    # 2. Liftoff -> 50 ft AGL (54 -> cleanup_kias, Flaps 1)
    h_50 = 15.24
    h_cleanup = cleanup_alt_agl_ft * 0.3048
    h_target = target_alt_agl_ft * 0.3048
    v_50_mid = 0.5 * (54.0 + cleanup_kias)
    rpm_50 = static_rpm + 130.0 + (v_50_mid - 54.0) * 3.6

    p_50 = viper_sd4_performance(
        1, v_50_mid, rpm_50, None, da_ft, mass_kg, blade_pitch_deg
    )
    v54_tas = (54.0 * 0.514444) / math.sqrt(sigma)
    v_cleanup_tas = (cleanup_kias * 0.514444) / math.sqrt(sigma)
    dh_50 = h_50 + ((v_cleanup_tas ** 2) - (v54_tas ** 2)) / (2.0 * 9.80665)
    t_to_50 = dh_50 / max(p_50["roc_fpm"] / 196.8504, 0.2)
    v_gs_50 = max(p_50["v_tas_ms"] - v_hw, 5.0)
    s_to_50 = t_to_50 * v_gs_50
    eff_roc_50 = round((h_50 / t_to_50) * 196.8504)
    eff_grad_50 = round((h_50 / max(s_to_50, 1.0)) * 100.0, 1)

    # 3. 50 ft -> cleanup_alt_agl_ft (cleanup_kias steady, Flaps 1)
    rpm_cleanup = static_rpm + 130.0 + (cleanup_kias - 54.0) * 4.1
    da_cleanup_mid_seg3 = da_ft + 0.5 * (50.0 + cleanup_alt_agl_ft)
    p_cleanup = viper_sd4_performance(
        1, cleanup_kias, rpm_cleanup, None, da_cleanup_mid_seg3, mass_kg, blade_pitch_deg
    )
    if h_cleanup > h_50:
        t_50_to_cleanup = (h_cleanup - h_50) / max(p_cleanup["roc_fpm"] / 196.8504, 0.2)
        v_gs_cleanup = max(p_cleanup["v_tas_ms"] - v_hw, 5.0)
        s_50_to_cleanup = t_50_to_cleanup * v_gs_cleanup
        eff_roc_cleanup = round(p_cleanup["roc_fpm"])
        eff_grad_cleanup = _ground_gradient_pct(eff_roc_cleanup, v_gs_cleanup)
    else:
        t_50_to_cleanup = 0.0
        s_50_to_cleanup = 0.0
        eff_roc_cleanup = eff_roc_50
        eff_grad_cleanup = eff_grad_50

    # 4. cleanup_alt_agl_ft -> target_alt_agl_ft (Clean Flaps 0 deg, accel cleanup_kias -> target_clean_kias)
    da_clean_mid = da_ft + 0.5 * (cleanup_alt_agl_ft + target_alt_agl_ft)
    sigma_mid = max((1.0 - 6.8756e-6 * da_clean_mid), 0.1) ** 4.2559
    v_clean_mid = 0.5 * (cleanup_kias + target_clean_kias)
    rpm_clean = static_rpm + 130.0 + (target_clean_kias - 54.0) * 5.0

    p_clean = viper_sd4_performance(
        0, v_clean_mid, rpm_clean, None, da_clean_mid, mass_kg, blade_pitch_deg
    )
    v_target_tas = (target_clean_kias * 0.514444) / math.sqrt(sigma_mid)
    dh_accel_m = ((v_target_tas ** 2) - (v_cleanup_tas ** 2)) / (2.0 * 9.80665)
    dh_clean = (h_target - h_cleanup) + dh_accel_m
    roc_clean_ms = max(p_clean["roc_fpm"] / 196.8504, 0.2)
    t_clean = dh_clean / roc_clean_ms
    t_accel_penalty = dh_accel_m / roc_clean_ms
    v_gs_clean = max(p_clean["v_tas_ms"] - v_hw, 5.0)
    s_clean = t_clean * v_gs_clean
    s_accel_penalty = t_accel_penalty * v_gs_clean
    eff_roc_clean = round(((h_target - h_cleanup) / max(t_clean, 0.1)) * 196.8504)
    eff_grad_clean = round(((h_target - h_cleanup) / max(s_clean, 1.0)) * 100.0, 1)

    # Steady-state clean climb at target_clean_kias & target_alt_agl_ft
    da_target = da_ft + target_alt_agl_ft
    p_steady = viper_sd4_performance(
        0, target_clean_kias, rpm_clean, None, da_target, mass_kg, blade_pitch_deg, 0.0, headwind_kt
    )
    steady_roc = round(p_steady["roc_fpm"])
    steady_grad = p_steady["ground_gradient_pct"]

    # Cumulative Totals (from brake release)
    tot_dist_50 = s_ground + s_to_50
    tot_time_50 = t_ground + t_to_50

    tot_dist_cleanup = tot_dist_50 + s_50_to_cleanup
    tot_time_cleanup = tot_time_50 + t_50_to_cleanup

    tot_dist_target = tot_dist_cleanup + s_clean
    tot_time_target = tot_time_cleanup + t_clean

    c_alt = round(cleanup_alt_agl_ft)
    t_alt = round(target_alt_agl_ft)

    return {
        "field_da_ft": round(da_ft),
        "target_da_ft": round(da_target),
        "cleanup_alt_agl_ft": c_alt,
        "cleanup_kias": cleanup_kias,
        "target_clean_kias": target_clean_kias,
        "target_alt_agl_ft": t_alt,
        "seg1_ground_roll": {
            "dist_m": round(s_ground),
            "time_s": round(t_ground, 1),
            "roc_fpm": 0,
            "climb_gradient_pct": 0.0,
            "rpm": round(rpm_liftoff),
        },
        "seg2_liftoff_to_50ft": {
            "dist_m": round(s_to_50),
            "time_s": round(t_to_50, 1),
            "roc_fpm": eff_roc_50,
            "climb_gradient_pct": eff_grad_50,
            "rpm": round(rpm_50),
        },
        f"seg3_50ft_to_{c_alt}ft": {
            "dist_m": round(s_50_to_cleanup),
            "time_s": round(t_50_to_cleanup, 1),
            "roc_fpm": eff_roc_cleanup,
            "climb_gradient_pct": eff_grad_cleanup,
            "rpm": round(rpm_cleanup),
        },
        f"seg4_{c_alt}ft_to_{t_alt}ft_clean": {
            "dist_m": round(s_clean),
            "time_s": round(t_clean, 1),
            "roc_fpm": eff_roc_clean,
            "climb_gradient_pct": eff_grad_clean,
            "rpm": round(rpm_clean),
        },
        "accel_penalty": {
            "from_kias": cleanup_kias,
            "to_kias": target_clean_kias,
            "energy_alt_ft": round(dh_accel_m / 0.3048, 1),
            "time_s": round(t_accel_penalty, 1),
            "dist_m": round(s_accel_penalty),
        },
        "steady_clean_climb": {
            "roc_fpm": steady_roc,
            "climb_gradient_pct": steady_grad,
            "air_gradient_pct": p_steady["climb_gradient_pct"],
            "rpm": round(rpm_clean),
            "da_ft": round(da_target),
        },
        "milestones": {
            "at_50ft_dist_m": round(tot_dist_50),
            "at_50ft_time_s": round(tot_time_50, 1),
            "at_50ft_roc_fpm": eff_roc_50,
            "at_50ft_gradient_pct": eff_grad_50,
            "at_50ft_rpm": round(rpm_50),
            "at_cleanup_dist_m": round(tot_dist_cleanup),
            "at_cleanup_time_s": round(tot_time_cleanup, 1),
            "at_cleanup_roc_fpm": eff_roc_cleanup,
            "at_cleanup_gradient_pct": eff_grad_cleanup,
            "at_cleanup_rpm": round(rpm_cleanup),
            f"at_{t_alt}ft_dist_m": round(tot_dist_target),
            f"at_{t_alt}ft_time_s": round(tot_time_target, 1),
            f"at_{t_alt}ft_roc_fpm": eff_roc_clean,
            f"at_{t_alt}ft_gradient_pct": eff_grad_clean,
            f"at_{t_alt}ft_rpm": round(rpm_clean),
        },
    }


def viper_sd4_circuit_profile(
    elev_ft: float = 755.0,
    oat_c: float = 20.0,
    qnh_hpa: float = 1013.25,
    headwind_kt: float = 0.0,
    crosswind_kt: float = 0.0,
    turn_dir: str = "left",
    bank_angle_deg: float = 20.0,
    turn_alt_agl_ft: float = 500.0,
    target_alt_agl_ft: float = 1000.0,
    cleanup_alt_agl_ft: float = 200.0,
    cleanup_kias: float = 65.0,
    target_clean_kias: float = 75.0,
    surface: str = "tarmac",
    slope_pct: float = 0.0,
    mass_kg: float = 600.0,
    static_rpm: float = 5200.0,
    blade_pitch_deg: float = 24.2,
) -> dict:
    """
    Computes full 2D takeoff & circuit departure profile including clean-up at
    cleanup_alt_agl_ft (default 200 ft AGL) and cleanup_kias (default 65 KIAS)
    to target_clean_kias (default 75.0 KIAS), a 90-degree climbing turn at
    turn_alt_agl_ft (default 500 ft AGL), and segment-end RoC / climb gradient
    across every segment & waypoint.
    """
    if cleanup_alt_agl_ft < 50.0:
        raise ValueError("cleanup_alt_agl_ft must be >= 50 ft AGL")
    if turn_alt_agl_ft < cleanup_alt_agl_ft or target_alt_agl_ft < turn_alt_agl_ft:
        raise ValueError("Require cleanup_alt_agl_ft <= turn_alt_agl_ft <= target_alt_agl_ft")
    if cleanup_kias < 54.0:
        raise ValueError("cleanup_kias must be >= 54 KIAS (liftoff speed)")

    da_ft = compute_density_altitude(elev_ft, oat_c, qnh_hpa)
    sigma = max((1.0 - 6.8756e-6 * da_ft), 0.1) ** 4.2559
    rho = 1.225 * sigma
    v_hw = headwind_kt * 0.514444
    v_cw = crosswind_kt * 0.514444

    # 1. Ground Roll
    s_ground, t_ground = _integrate_ground_roll(
        da_ft, sigma, rho, v_hw, surface, slope_pct, mass_kg, static_rpm, blade_pitch_deg
    )

    # 2. Liftoff -> 50 ft AGL (54 -> cleanup_kias)
    h_50 = 15.24
    h_cleanup = cleanup_alt_agl_ft * 0.3048
    h_turn = turn_alt_agl_ft * 0.3048
    h_target = target_alt_agl_ft * 0.3048
    v_50_mid = 0.5 * (54.0 + cleanup_kias)
    rpm_50 = static_rpm + 130.0 + (v_50_mid - 54.0) * 3.6

    p_50 = viper_sd4_performance(
        1, v_50_mid, rpm_50, None, da_ft, mass_kg, blade_pitch_deg
    )
    v54_tas = (54.0 * 0.514444) / math.sqrt(sigma)
    v_cleanup_tas = (cleanup_kias * 0.514444) / math.sqrt(sigma)
    dh_50 = h_50 + ((v_cleanup_tas ** 2) - (v54_tas ** 2)) / (2.0 * 9.80665)
    t_to_50 = dh_50 / max(p_50["roc_fpm"] / 196.8504, 0.2)
    v_gs_50 = max(p_50["v_tas_ms"] - v_hw, 5.0)
    s_to_50 = t_to_50 * v_gs_50
    roc_50 = round((h_50 / t_to_50) * 196.8504)
    grad_50 = round((h_50 / max(s_to_50, 1.0)) * 100.0, 1)

    # 3. 50 ft -> cleanup_alt_agl_ft (cleanup_kias steady)
    rpm_cleanup = static_rpm + 130.0 + (cleanup_kias - 54.0) * 4.1
    da_cleanup_mid_seg3 = da_ft + 0.5 * (50.0 + cleanup_alt_agl_ft)
    p_cleanup = viper_sd4_performance(
        1, cleanup_kias, rpm_cleanup, None, da_cleanup_mid_seg3, mass_kg, blade_pitch_deg
    )
    if h_cleanup > h_50:
        t_50_to_cleanup = (h_cleanup - h_50) / max(p_cleanup["roc_fpm"] / 196.8504, 0.2)
        v_gs_cleanup = max(p_cleanup["v_tas_ms"] - v_hw, 5.0)
        s_50_to_cleanup = t_50_to_cleanup * v_gs_cleanup
        roc_cleanup = round(p_cleanup["roc_fpm"])
        grad_cleanup = _ground_gradient_pct(roc_cleanup, v_gs_cleanup)
    else:
        t_50_to_cleanup = 0.0
        s_50_to_cleanup = 0.0
        roc_cleanup = roc_50
        grad_cleanup = grad_50

    # 4. cleanup_alt_agl_ft -> Turn Altitude (Clean Flaps 0 deg, Accel cleanup_kias -> target_clean_kias)
    da_4a = da_ft + 0.5 * (cleanup_alt_agl_ft + turn_alt_agl_ft)
    sigma_4a = max((1.0 - 6.8756e-6 * da_4a), 0.1) ** 4.2559
    v_mid = 0.5 * (cleanup_kias + target_clean_kias)
    rpm_clean = static_rpm + 130.0 + (target_clean_kias - 54.0) * 5.0
    p_4a = viper_sd4_performance(
        0, v_mid, rpm_clean, None, da_4a, mass_kg, blade_pitch_deg, 0.0
    )
    v_clean_tas = (target_clean_kias * 0.514444) / math.sqrt(sigma_4a)
    dh_accel_m = ((v_clean_tas ** 2) - (v_cleanup_tas ** 2)) / (2.0 * 9.80665)
    dh_4a = (h_turn - h_cleanup) + dh_accel_m
    roc_4a_ms = max(p_4a["roc_fpm"] / 196.8504, 0.2)
    t_to_turn = dh_4a / roc_4a_ms
    t_accel_penalty = dh_accel_m / roc_4a_ms
    v_gs_4a = max(p_4a["v_tas_ms"] - v_hw, 5.0)
    s_to_turn = t_to_turn * v_gs_4a
    s_accel_penalty = t_accel_penalty * v_gs_4a
    roc_4a = round(((h_turn - h_cleanup) / max(t_to_turn, 0.1)) * 196.8504)
    grad_4a = round(((h_turn - h_cleanup) / max(s_to_turn, 1.0)) * 100.0, 1)

    x_turn_start = s_ground + s_to_50 + s_50_to_cleanup + s_to_turn
    t_turn_start = t_ground + t_to_50 + t_50_to_cleanup + t_to_turn

    # 5. 90-deg Climbing Turn at turn_alt_agl_ft
    da_turn = da_ft + turn_alt_agl_ft + 100.0
    p_turn = viper_sd4_performance(
        0,
        target_clean_kias,
        rpm_clean,
        None,
        da_turn,
        mass_kg,
        blade_pitch_deg,
        bank_angle_deg,
    )
    g = 9.80665
    tan_bank = math.tan(math.radians(bank_angle_deg))
    v_tas_turn = p_turn["v_tas_ms"]
    turn_radius_m = (v_tas_turn ** 2) / (g * tan_bank)
    omega_turn = (g * tan_bank) / v_tas_turn
    t_turn = (math.pi / 2.0) / omega_turn
    arc_length_m = turn_radius_m * (math.pi / 2.0)
    alt_gain_turn_m = max(p_turn["roc_fpm"] / 196.8504, 0.2) * t_turn
    alt_after_turn_ft = turn_alt_agl_ft + (alt_gain_turn_m / 0.3048)

    sign = -1.0 if turn_dir.lower() == "left" else 1.0
    x_turn_end = x_turn_start + turn_radius_m - v_hw * t_turn
    y_turn_end = sign * turn_radius_m - v_cw * t_turn
    ground_arc_turn = math.hypot(x_turn_end - x_turn_start, y_turn_end)
    roc_turn = round(p_turn["roc_fpm"])
    grad_turn = round((alt_gain_turn_m / max(ground_arc_turn, 1.0)) * 100.0, 1)

    # 6. Crosswind Leg Climb to target_alt_agl_ft
    da_cross = da_ft + 0.5 * (alt_after_turn_ft + target_alt_agl_ft)
    p_cross = viper_sd4_performance(
        0,
        target_clean_kias,
        rpm_clean,
        None,
        da_cross,
        mass_kg,
        blade_pitch_deg,
        0.0,
    )
    rem_alt_m = max(h_target - (h_turn + alt_gain_turn_m), 0.0)
    t_cross = rem_alt_m / max(p_cross["roc_fpm"] / 196.8504, 0.2)
    v_gs_cross_lat = max(p_cross["v_tas_ms"] - sign * v_cw, 5.0)
    dy_cross = sign * v_gs_cross_lat * t_cross
    dx_cross = -v_hw * t_cross
    roc_cross = round(p_cross["roc_fpm"])
    grad_cross = _ground_gradient_pct(roc_cross, math.hypot(v_gs_cross_lat, v_hw))

    # Cumulative Waypoint Coordinates & Times
    dist_50 = s_ground + s_to_50
    time_50 = t_ground + t_to_50

    dist_cleanup = dist_50 + s_50_to_cleanup
    time_cleanup = time_50 + t_50_to_cleanup

    time_turn_start = t_turn_start
    time_turn_end = time_turn_start + t_turn
    dist_cross = math.hypot(dx_cross, dy_cross)
    time_final = time_turn_end + t_cross
    da_target = da_ft + target_alt_agl_ft

    c_alt = round(cleanup_alt_agl_ft)
    t_alt = round(target_alt_agl_ft)
    turn_alt = round(turn_alt_agl_ft)

    return {
        "field_da_ft": round(da_ft),
        "target_da_ft": round(da_target),
        "cleanup_alt_agl_ft": c_alt,
        "cleanup_kias": cleanup_kias,
        "target_clean_kias": target_clean_kias,
        "clean_climb_rpm": round(rpm_clean),
        "accel_penalty": {
            "from_kias": cleanup_kias,
            "to_kias": target_clean_kias,
            "energy_alt_ft": round(dh_accel_m / 0.3048, 1),
            "time_s": round(t_accel_penalty, 1),
            "dist_m": round(s_accel_penalty),
        },
        "segments": {
            "seg1_ground_roll": {"dist_m": round(s_ground), "time_s": round(t_ground, 1), "roc_fpm": 0, "climb_gradient_pct": 0.0},
            "seg2_liftoff_to_50ft": {"dist_m": round(s_to_50), "time_s": round(t_to_50, 1), "roc_fpm": roc_50, "climb_gradient_pct": grad_50},
            f"seg3_50ft_to_{c_alt}ft": {"dist_m": round(s_50_to_cleanup), "time_s": round(t_50_to_cleanup, 1), "roc_fpm": roc_cleanup, "climb_gradient_pct": grad_cleanup},
            f"seg4_{c_alt}ft_to_{turn_alt}ft_clean": {"dist_m": round(s_to_turn), "time_s": round(t_to_turn, 1), "roc_fpm": roc_4a, "climb_gradient_pct": grad_4a},
            "seg5_90deg_climbing_turn": {"dist_m": round(arc_length_m), "time_s": round(t_turn, 1), "roc_fpm": roc_turn, "climb_gradient_pct": grad_turn},
            f"seg6_crosswind_to_{t_alt}ft": {"dist_m": round(dist_cross), "time_s": round(t_cross, 1), "roc_fpm": roc_cross, "climb_gradient_pct": grad_cross},
        },
        "turn_metrics": {
            "bank_deg": bank_angle_deg,
            "turn_radius_m": round(turn_radius_m),
            "arc_length_m": round(arc_length_m),
            "turn_time_s": round(t_turn, 1),
            "turn_roc_fpm": roc_turn,
            "turn_gradient_pct": grad_turn,
            "alt_after_turn_ft": round(alt_after_turn_ft),
        },
        "waypoints": {
            "liftoff": {
                "x_m": round(s_ground),
                "y_m": 0,
                "time_s": round(t_ground, 1),
                "roc_fpm": 0,
                "climb_gradient_pct": 0.0,
            },
            "at_50ft": {
                "x_m": round(dist_50),
                "y_m": 0,
                "time_s": round(time_50, 1),
                "roc_fpm": roc_50,
                "climb_gradient_pct": grad_50,
            },
            f"at_{c_alt}ft_flaps_up": {
                "x_m": round(dist_cleanup),
                "y_m": 0,
                "time_s": round(time_cleanup, 1),
                "roc_fpm": roc_cleanup,
                "climb_gradient_pct": grad_cleanup,
            },
            "start_90deg_turn": {
                "x_m": round(x_turn_start),
                "y_m": 0,
                "time_s": round(time_turn_start, 1),
                "roc_fpm": roc_4a,
                "climb_gradient_pct": grad_4a,
            },
            "end_90deg_turn": {
                "x_m": round(x_turn_end),
                "y_m": round(y_turn_end),
                "time_s": round(time_turn_end, 1),
                "roc_fpm": roc_turn,
                "climb_gradient_pct": grad_turn,
            },
            "reach_pattern_alt": {
                "x_m": round(x_turn_end + dx_cross),
                "y_m": round(y_turn_end + dy_cross),
                "time_s": round(time_final, 1),
                "roc_fpm": roc_cross,
                "climb_gradient_pct": grad_cross,
            },
        },
    }


def _ask_float(state: dict, key: str, prompt: str) -> float:
    default = float(state[key])
    while True:
        raw = input(f"{prompt} [{default}]: ").strip()
        if not raw:
            return default
        try:
            val = float(raw)
            state[key] = val
            return val
        except ValueError:
            print("  Invalid number. Please enter a numeric value.")


def _ask_int(state: dict, key: str, prompt: str, valid: tuple[int, ...] | None = None) -> int:
    default = int(state[key])
    while True:
        raw = input(f"{prompt} [{default}]: ").strip()
        if not raw:
            return default
        try:
            val = int(raw)
            if valid and val not in valid:
                print(f"  Invalid choice. Allowed values: {valid}")
                continue
            state[key] = val
            return val
        except ValueError:
            print("  Invalid integer. Please enter a whole number.")


def _ask_str(state: dict, key: str, prompt: str, valid: tuple[str, ...]) -> str:
    default = str(state[key])
    while True:
        raw = input(f"{prompt} ({'/'.join(valid)}) [{default}]: ").strip().lower()
        val = raw if raw else default
        if val in valid:
            state[key] = val
            return val
        print(f"  Invalid choice. Please enter one of: {', '.join(valid)}")


def _ask_optional_float(state: dict, key: str, prompt: str) -> float | None:
    default = state[key]
    disp = "auto" if default is None else f"{default}"
    while True:
        raw = input(f"{prompt} (enter 'auto' to clear) [{disp}]: ").strip().lower()
        if not raw:
            return default
        if raw in ("auto", "none", "clear", "-"):
            state[key] = None
            return None
        try:
            val = float(raw)
            state[key] = val
            return val
        except ValueError:
            print("  Invalid input. Enter a number or 'auto'.")


def run_cli() -> None:
    state = load_state()
    print("==========================================================")
    print("  TOMARK VIPER SD4 RTC (600 kg / Rotax 912 ULS / DUC Prop)  ")
    print("  * Entered values are remembered across runs & modes *   ")
    print("==========================================================")

    while True:
        print("\nSelect calculation mode:")
        print("  1) Straight-Out Takeoff & Pattern Climb")
        print("  2) Circuit Departure (with 90-deg Turn)")
        print("  3) Steady Flight Point (Thrust, Drag, MAP, Climb & Fuel)")
        print("  4) Reset all saved values to factory defaults")
        print("  0) Exit")

        choice = input("Enter choice [1]: ").strip() or "1"

        if choice == "0":
            save_state(state)
            print("Saved settings. Safe flights!")
            break

        elif choice == "4":
            state = DEFAULT_STATE.copy()
            save_state(state)
            print("All values reset to defaults.")
            continue

        elif choice in ("1", "2"):
            print("\n--- Airfield & Weather Inputs (Press Enter to keep saved value) ---")
            elev_ft = _ask_float(state, "elev_ft", "Airfield elevation (ft)")
            oat_c = _ask_float(state, "oat_c", "Outside Air Temperature OAT (C)")
            qnh_hpa = _ask_float(state, "qnh_hpa", "QNH altimeter setting (hPa)")
            surface = _ask_str(state, "surface", "Runway surface", ("tarmac", "dry_grass", "wet_grass"))
            slope_pct = _ask_float(state, "slope_pct", "Runway slope (+% uphill, -% downhill)")
            headwind_kt = _ask_float(state, "headwind_kt", "Headwind component (+kt head, -kt tail)")

            print("\n--- Aircraft & Climb Profile Inputs ---")
            mass_kg = _ask_float(state, "mass_kg", "Takeoff mass (kg)")
            static_rpm = _ask_float(state, "static_rpm", "Static full-throttle RPM")
            while True:
                cleanup_alt_agl_ft = _ask_float(
                    state, "cleanup_alt_agl_ft", "Flap retraction / clean-up altitude (ft AGL, >= 50)"
                )
                if cleanup_alt_agl_ft >= 50.0:
                    break
                print("  Clean-up altitude must be at least 50 ft AGL.")
            while True:
                cleanup_kias = _ask_float(
                    state, "cleanup_kias", f"Flap retraction / clean-up speed at {round(cleanup_alt_agl_ft)} ft (KIAS, >= 54)"
                )
                if cleanup_kias >= 54.0:
                    break
                print("  Clean-up speed must be at least 54 KIAS (liftoff speed).")
            target_clean_kias = _ask_float(state, "target_clean_kias", "Target clean climb speed (KIAS)")
            while True:
                target_alt_agl_ft = _ask_float(
                    state, "target_alt_agl_ft", f"Pattern/target altitude (ft AGL, >= {round(cleanup_alt_agl_ft)})"
                )
                if target_alt_agl_ft >= cleanup_alt_agl_ft:
                    break
                print(f"  Target altitude must be at least {round(cleanup_alt_agl_ft)} ft AGL.")

            c_alt = round(cleanup_alt_agl_ft)
            t_alt = round(target_alt_agl_ft)

            if choice == "1":
                res = viper_sd4_takeoff_profile(
                    elev_ft=elev_ft,
                    oat_c=oat_c,
                    qnh_hpa=qnh_hpa,
                    headwind_kt=headwind_kt,
                    surface=surface,
                    slope_pct=slope_pct,
                    cleanup_alt_agl_ft=cleanup_alt_agl_ft,
                    cleanup_kias=cleanup_kias,
                    target_clean_kias=target_clean_kias,
                    target_alt_agl_ft=target_alt_agl_ft,
                    mass_kg=mass_kg,
                    static_rpm=static_rpm,
                )
                sc = res["steady_clean_climb"]
                ap = res["accel_penalty"]

                # Auto-sync Mode 3 defaults to match stabilized target climb point
                state["flaps_pos"] = 0
                state["kias"] = float(target_clean_kias)
                state["rpm"] = float(sc["rpm"])
                state["map_inhg"] = None
                state["steady_alt_ft"] = float(elev_ft + target_alt_agl_ft)
                state["density_alt_ft"] = float(sc["da_ft"])
                state["bank_deg_steady"] = 0.0
                save_state(state)

                print(f"\n=== STRAIGHT-OUT RESULTS (Field Density Alt: {res['field_da_ft']} ft) ===")
                for seg_name in (
                    "seg1_ground_roll",
                    "seg2_liftoff_to_50ft",
                    f"seg3_50ft_to_{c_alt}ft",
                    f"seg4_{c_alt}ft_to_{t_alt}ft_clean",
                ):
                    seg = res[seg_name]
                    print(
                        f"  {seg_name:30s}: {seg['dist_m']:5d} m | {seg['time_s']:5.1f} s | "
                        f"RoC: {seg['roc_fpm']:+4d} ft/min | Grad: {seg['climb_gradient_pct']:+4.1f}% | "
                        f"RPM: {seg['rpm']}"
                    )
                print(
                    f"  -> Accel Cost ({ap['from_kias']:.0f}->{ap['to_kias']:.0f} KIAS)   : "
                    f"+{ap['dist_m']:4d} m | +{ap['time_s']:4.1f} s | "
                    f"Energy Alt Penalty: {ap['energy_alt_ft']:+.1f} ft"
                )
                print("--- Cumulative Milestones (RoC & Grad at Segment End) ---")
                m = res["milestones"]
                print(
                    f"  50 ft AGL Obstacle            : {m['at_50ft_dist_m']:5d} m | {m['at_50ft_time_s']:5.1f} s | "
                    f"RoC: {m['at_50ft_roc_fpm']:+4d} ft/min | Grad: {m['at_50ft_gradient_pct']:+4.1f}% | "
                    f"RPM: {m['at_50ft_rpm']} (EASA 1.25x: {round(m['at_50ft_dist_m'] * 1.25)} m)"
                )
                cleanup_label = f"{c_alt} ft AGL (Flaps->0 @ {cleanup_kias:.0f}kt)"
                print(
                    f"  {cleanup_label:30s}: {m['at_cleanup_dist_m']:5d} m | {m['at_cleanup_time_s']:5.1f} s | "
                    f"RoC: {m['at_cleanup_roc_fpm']:+4d} ft/min | Grad: {m['at_cleanup_gradient_pct']:+4.1f}% | "
                    f"RPM: {m['at_cleanup_rpm']}"
                )
                target_label = f"{t_alt} ft AGL ({target_clean_kias} KIAS)"
                print(
                    f"  {target_label:30s}: "
                    f"{m[f'at_{t_alt}ft_dist_m']:5d} m | {m[f'at_{t_alt}ft_time_s']:5.1f} s | "
                    f"RoC: {m[f'at_{t_alt}ft_roc_fpm']:+4d} ft/min | Grad: {m[f'at_{t_alt}ft_gradient_pct']:+4.1f}% | "
                    f"RPM: {m[f'at_{t_alt}ft_rpm']}"
                )
                print(
                    f"  Steady Climb at {t_alt} ft AGL   : "
                    f" RoC: {sc['roc_fpm']:+4d} ft/min | Ground Grad: {sc['climb_gradient_pct']:+4.1f}% "
                    f"(Air Grad: {sc['air_gradient_pct']:+4.1f}%) | "
                    f"RPM: {sc['rpm']} | DA: {sc['da_ft']} ft"
                )
                print("  [Mode 3 defaults synced to this steady climb point]")

            else:
                crosswind_kt = _ask_float(state, "crosswind_kt", "Crosswind (+kt from right, -kt from left)")
                turn_dir = _ask_str(state, "turn_dir", "Circuit turn direction", ("left", "right"))
                if state["turn_alt_agl_ft"] < cleanup_alt_agl_ft:
                    state["turn_alt_agl_ft"] = float(max(500.0, cleanup_alt_agl_ft))
                while True:
                    turn_alt_agl_ft = _ask_float(
                        state, "turn_alt_agl_ft", f"Turn initiation altitude (ft AGL, {c_alt}..{t_alt})"
                    )
                    if cleanup_alt_agl_ft <= turn_alt_agl_ft <= target_alt_agl_ft:
                        break
                    print(f"  Turn altitude must be between {c_alt} and {t_alt} ft AGL.")
                bank_angle_deg = _ask_float(state, "bank_angle_deg", "Bank angle during turn (deg)")

                res = viper_sd4_circuit_profile(
                    elev_ft=elev_ft,
                    oat_c=oat_c,
                    qnh_hpa=qnh_hpa,
                    headwind_kt=headwind_kt,
                    crosswind_kt=crosswind_kt,
                    turn_dir=turn_dir,
                    bank_angle_deg=bank_angle_deg,
                    turn_alt_agl_ft=turn_alt_agl_ft,
                    target_alt_agl_ft=target_alt_agl_ft,
                    cleanup_alt_agl_ft=cleanup_alt_agl_ft,
                    cleanup_kias=cleanup_kias,
                    target_clean_kias=target_clean_kias,
                    surface=surface,
                    slope_pct=slope_pct,
                    mass_kg=mass_kg,
                    static_rpm=static_rpm,
                )

                # Auto-sync Mode 3 defaults to match stabilized target climb point
                state["flaps_pos"] = 0
                state["kias"] = float(target_clean_kias)
                state["rpm"] = float(res["clean_climb_rpm"])
                state["map_inhg"] = None
                state["steady_alt_ft"] = float(elev_ft + target_alt_agl_ft)
                state["density_alt_ft"] = float(res["target_da_ft"])
                state["bank_deg_steady"] = 0.0
                save_state(state)

                tm = res["turn_metrics"]
                ap = res["accel_penalty"]
                print(f"\n=== CIRCUIT RESULTS (Field Density Alt: {res['field_da_ft']} ft | Clean Climb RPM: {res['clean_climb_rpm']}) ===")
                print(
                    f"  90-deg Turn ({tm['bank_deg']} deg bank): Radius = {tm['turn_radius_m']} m, "
                    f"Arc = {tm['arc_length_m']} m, Time = {tm['turn_time_s']} s, "
                    f"RoC = {tm['turn_roc_fpm']:+d} ft/min, Grad = {tm['turn_gradient_pct']:+.1f}% "
                    f"(Exit Alt: {tm['alt_after_turn_ft']} ft AGL)"
                )
                print("--- Segment Breakdown ---")
                for seg_name, seg in res["segments"].items():
                    print(
                        f"  {seg_name:30s}: {seg['dist_m']:5d} m | {seg['time_s']:5.1f} s | "
                        f"RoC: {seg['roc_fpm']:+4d} ft/min | Grad: {seg['climb_gradient_pct']:+4.1f}%"
                    )
                print(
                    f"    -> Accel Cost ({ap['from_kias']:.0f}->{ap['to_kias']:.0f} KIAS)   : "
                    f"+{ap['dist_m']:4d} m | +{ap['time_s']:4.1f} s | "
                    f"Energy Alt Penalty: {ap['energy_alt_ft']:+.1f} ft"
                )
                print("--- 2D Ground Track Waypoints (RoC & Grad at Segment End) ---")
                for wp, d in res["waypoints"].items():
                    print(
                        f"  {wp:22s}: X={d['x_m']:5d} m, Y={d['y_m']:5d} m, t={d['time_s']:5.1f} s | "
                        f"RoC: {d['roc_fpm']:+4d} ft/min | Grad: {d['climb_gradient_pct']:+4.1f}%"
                    )
                print("  [Mode 3 defaults synced to this steady climb point]")

        elif choice == "3":
            print("\n--- Steady Flight Point Inputs (Press Enter to keep saved value) ---")
            flaps_pos = _ask_int(state, "flaps_pos", "Flaps position (0=UP, 1=15, 2=30, 3=40)", (0, 1, 2, 3))
            kias = _ask_float(state, "kias", "Indicated Airspeed (KIAS)")
            rpm = _ask_float(state, "rpm", "Engine RPM")
            map_inhg = _ask_optional_float(state, "map_inhg", "Manifold Pressure MAP inHg")
            da_mode = _ask_str(
                state,
                "da_input_mode",
                "Altitude input method ('da' = direct Density Alt, 'wx' = Alt + OAT + QNH)",
                ("da", "wx"),
            )
            if da_mode == "wx":
                steady_alt_ft = _ask_float(state, "steady_alt_ft", "Indicated altitude MSL (ft)")
                oat_c = _ask_float(state, "oat_c", "Outside Air Temperature OAT (C)")
                qnh_hpa = _ask_float(state, "qnh_hpa", "QNH altimeter setting (hPa)")
                da_ft = round(compute_density_altitude(steady_alt_ft, oat_c, qnh_hpa), 1)
                state["density_alt_ft"] = da_ft
                print(f"  -> Computed Density Altitude: {round(da_ft)} ft")
            else:
                da_ft = _ask_float(state, "density_alt_ft", "Density Altitude (ft)")

            mass_kg = _ask_float(state, "mass_kg", "Aircraft mass (kg)")
            bank_deg = _ask_float(state, "bank_deg_steady", "Bank angle (deg)")
            headwind_kt = _ask_float(state, "headwind_kt", "Headwind component (+kt head, -kt tail)")
            save_state(state)

            res = viper_sd4_performance(
                flaps_pos=flaps_pos,
                kias=kias,
                rpm=rpm,
                map_inhg=map_inhg,
                density_alt_ft=da_ft,
                mass_kg=mass_kg,
                bank_angle_deg=bank_deg,
                headwind_kt=headwind_kt,
            )
            print(f"\n=== STEADY FLIGHT PERFORMANCE (Density Alt: {round(da_ft)} ft) ===")
            print(f"  MAP / Power      : {res['map_inhg']} inHg  ({res['power_pct']:.0f}% power)")
            print(f"  Thrust / Drag    : {res['thrust_N']} N  /  {res['drag_N']} N")
            print(
                f"  TAS / Groundspd  : {res['v_tas_ms']} m/s ({res['v_tas_ms'] * 1.94384:.1f} KTAS)  /  "
                f"{res['v_gs_ms']} m/s ({res['v_gs_ms'] * 1.94384:.1f} kt GS)"
            )
            print(
                f"  Climb / Gradient : {res['roc_fpm']:+.0f} ft/min  |  "
                f"Ground Grad: {res['ground_gradient_pct']:+.1f}% (Air Grad: {res['climb_gradient_pct']:+.1f}%)"
            )
            print(f"  Fuel Burn        : {res['fuel_burn_lph']} L/h")

        else:
            print("Invalid option. Please choose 0, 1, 2, 3, or 4.")


if __name__ == "__main__":
    run_cli()
