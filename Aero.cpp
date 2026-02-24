// ============================================================
//  aero.cpp — Aerodynamics physics implementation
// ============================================================

#include "aero.h"
#include <iostream>
#include <iomanip>
#include <cmath>
#include <stdexcept>
#include <string>
#include <algorithm>

// ─── ATMOSPHERE (ISA) ────────────────────────────────────────

Atmosphere computeISA(double altitude_m, double temp_offset_K) {
    using namespace Phys;

    if (altitude_m < 0.0)
        throw std::invalid_argument("Altitude must be >= 0 m");
    if (altitude_m > 11000.0)
        throw std::invalid_argument("Model only valid in troposphere (0–11 000 m)");

    // Temperature [K]
    double T = T0 - L * altitude_m + temp_offset_K;

    // Pressure via barometric formula (ISA troposphere)
    // P = P0 * (T_base / T0)^(g / (R·L))   where T_base = T0 - L·h
    // Note: use T without temp offset for pressure — ISA convention
    double T_base = T0 - L * altitude_m;
    double P = P0 * std::pow(T_base / T0, g / (R_air * L));

    // Density [kg/m³] via ideal gas law ρ = P / (R·T)
    double rho = P / (R_air * T);

    // Speed of sound [m/s]  a = sqrt(γ·R·T)
    double a = std::sqrt(gamma_air * R_air * T);

    // Dynamic viscosity via Sutherland's law
    double mu = sutherlandViscosity(T);

    return { T, P, rho, a, mu };
}

// ─── SUTHERLAND VISCOSITY ────────────────────────────────────

double sutherlandViscosity(double T_K) {
    using namespace Phys;
    // μ = μ₀ · (T/T_ref)^(3/2) · (T_ref + S) / (T + S)
    return mu0 * std::pow(T_K / T_suth, 1.5) * (T_suth + S_suth) / (T_K + S_suth);
}

// ─── PRANDTL-GLAUERT COMPRESSIBILITY ────────────────────────

double prandtlGlauertFactor(double mach) {
    if (mach < 0.0) mach = 0.0;

    if (mach < 0.3) {
        return 1.0;  // incompressible regime — no correction needed
    }
    if (mach < 0.85) {
        // Classical P-G correction: β = 1/sqrt(1 - Ma²)
        return 1.0 / std::sqrt(1.0 - mach * mach);
    }
    // Transonic divergence region (Ma 0.85 – ~1.0)
    // Use modified Kármán–Tsien correction + wave drag onset
    // Simplified: blend P-G with empirical drag rise factor
    double pg   = 1.0 / std::sqrt(std::abs(1.0 - mach * mach) + 1e-6);
    double wave = 1.0 + 8.0 * std::pow(mach - 0.85, 2.0); // drag rise
    return pg * wave;
}

// ─── FULL ANALYSIS ───────────────────────────────────────────

AeroResult analyze(const VehicleParams& vp, const FlightCondition& fc) {
    using namespace Phys;

    // Validate inputs
    if (vp.cd < 0.0 || vp.cd > 5.0)
        throw std::invalid_argument("Cd out of physical range (0–5)");
    if (vp.frontal_area <= 0.0)
        throw std::invalid_argument("Frontal area must be positive");
    if (vp.mass <= 0.0)
        throw std::invalid_argument("Mass must be positive");
    if (vp.wheelbase <= 0.0)
        throw std::invalid_argument("Wheelbase must be positive");
    if (vp.crr < 0.0 || vp.crr > 0.2)
        throw std::invalid_argument("Crr out of physical range (0–0.2)");

    // Atmosphere at altitude
    Atmosphere atmo = computeISA(fc.altitude_m, fc.temp_offset_K);

    // Relative airspeed = vehicle speed + headwind
    double v_rel = fc.vehicle_speed_ms + fc.headwind_ms;

    // Mach number
    double mach = std::abs(v_rel) / atmo.a;

    // Prandtl-Glauert compressibility correction on Cd
    double pg_factor  = prandtlGlauertFactor(mach);
    double cd_corr    = vp.cd * pg_factor;
    double cl_corr    = vp.cl * pg_factor;

    // Dynamic pressure  q = ½·ρ·v²  [Pa]
    double q = 0.5 * atmo.rho * v_rel * v_rel;

    // Aerodynamic drag force  Fd = q · Cd · A  [N]
    double F_drag = q * cd_corr * vp.frontal_area;

    // Lift / downforce  Fl = q · Cl · A  [N]
    // Negative Cl → negative Fl → downforce (increases normal force)
    double F_lift = q * cl_corr * vp.frontal_area;

    // Normal force on tires (weight minus lift component)
    double F_weight = vp.mass * g;
    double F_normal = F_weight - F_lift;  // downforce makes F_normal larger

    // Rolling resistance  Frr = Crr · Fn  [N]
    double F_rolling = vp.crr * F_normal;

    // Total resistance
    double F_total = F_drag + F_rolling;

    // Power [kW] — use vehicle speed (not airspeed) for power calculation
    double v_veh    = fc.vehicle_speed_ms;
    double P_drag   = (F_drag   * v_veh) / 1000.0;
    double P_total  = (F_total  * v_veh) / 1000.0;

    // Reynolds number  Re = ρ·v·L / μ
    double reynolds = atmo.rho * std::abs(v_rel) * vp.wheelbase / atmo.mu;

    AeroResult res;
    res.F_drag          = F_drag;
    res.F_lift          = F_lift;
    res.F_rolling       = F_rolling;
    res.F_total         = F_total;
    res.P_drag          = P_drag;
    res.P_total         = P_total;
    res.mach            = mach;
    res.reynolds        = reynolds;
    res.cd_corrected    = cd_corr;
    res.dynamic_pressure= q;
    res.atmo            = atmo;

    return res;
}

// ─── TOP SPEED ESTIMATOR ─────────────────────────────────────
// Bisection method: find v where (F_drag + F_rr) × v = P_drive

double estimateTopSpeed(const VehicleParams& vp, double altitude_m,
                        double drive_power_W, double tol) {
    double lo = 0.1, hi = 300.0;  // m/s

    FlightCondition fc;
    fc.altitude_m       = altitude_m;
    fc.temp_offset_K    = 0.0;
    fc.headwind_ms      = 0.0;

    for (int iter = 0; iter < 200; ++iter) {
        double mid = (lo + hi) / 2.0;
        fc.vehicle_speed_ms = mid;
        AeroResult res = analyze(vp, fc);
        double P_required = res.F_total * mid;  // W

        if (P_required < drive_power_W)
            lo = mid;
        else
            hi = mid;

        if ((hi - lo) < tol) break;
    }

    return (lo + hi) / 2.0;
}

// ─── REPORT PRINTER ──────────────────────────────────────────

static void separator(char c = '-', int w = 60) {
    std::cout << std::string(w, c) << '\n';
}

static void row(const std::string& label, double val,
                const std::string& unit, int w = 32) {
    std::cout << "  " << std::left  << std::setw(w) << label
              << std::right << std::fixed << std::setprecision(4) << val
              << "  " << unit << '\n';
}

void printReport(const VehicleParams& vp, const FlightCondition& fc,
                 const AeroResult& res) {
    separator('=');
    std::cout << "  AEROCALC — Vehicle Aerodynamics Report\n";
    separator('=');

    std::cout << "\n  [VEHICLE PARAMETERS]\n";
    separator();
    row("Drag coefficient (Cd)",       vp.cd,           "—");
    row("Lift coefficient (Cl)",       vp.cl,           "— (neg = downforce)");
    row("Frontal area",                vp.frontal_area, "m²");
    row("Mass",                        vp.mass,         "kg");
    row("Wheelbase / ref. length",     vp.wheelbase,    "m");
    row("Rolling resistance coeff.",   vp.crr,          "—");

    std::cout << "\n  [FLIGHT CONDITIONS]\n";
    separator();
    row("Altitude",                    fc.altitude_m,       "m ASL");
    row("Temperature offset (ISA±)",   fc.temp_offset_K,    "K");
    row("Vehicle speed",               fc.vehicle_speed_ms, "m/s");
    row("Vehicle speed",               fc.vehicle_speed_ms * 3.6, "km/h");
    row("Headwind",                    fc.headwind_ms,      "m/s");

    std::cout << "\n  [ATMOSPHERE (ISA)]\n";
    separator();
    row("Temperature",                 res.atmo.T - 273.15, "°C");
    row("Temperature",                 res.atmo.T,          "K");
    row("Pressure",                    res.atmo.P / 1000.0, "kPa");
    row("Air density (ρ)",             res.atmo.rho,        "kg/m³");
    row("Speed of sound (a)",          res.atmo.a,          "m/s");
    row("Dynamic viscosity (μ)",       res.atmo.mu * 1e5,   "×10⁻⁵ Pa·s");

    std::cout << "\n  [DIMENSIONLESS NUMBERS]\n";
    separator();
    row("Mach number (Ma)",            res.mach,            "—");
    row("Reynolds number (Re)",        res.reynolds / 1e6,  "×10⁶");
    row("Dynamic pressure (q)",        res.dynamic_pressure,"Pa");
    row("Cd (P-G corrected)",          res.cd_corrected,    "—");

    std::cout << "\n  [FORCES]\n";
    separator();
    row("Aerodynamic drag force",      res.F_drag,          "N");
    double lift_abs = std::abs(res.F_lift);
    std::string lift_label = res.F_lift >= 0 ? "Lift force (↑)" : "Downforce (↓)";
    row(lift_label,                    lift_abs,            "N");
    row("Normal force on tires",       vp.mass*Phys::g - res.F_lift, "N");
    row("Rolling resistance",          res.F_rolling,       "N");
    row("TOTAL resistance force",      res.F_total,         "N");

    std::cout << "\n  [POWER]\n";
    separator();
    row("Power to overcome drag",      res.P_drag,          "kW");
    row("Power to overcome drag",      res.P_drag * 1.341,  "hp");
    row("TOTAL power required",        res.P_total,         "kW");
    row("TOTAL power required",        res.P_total * 1.341, "hp");

    // Drag share
    double drag_share = (res.F_total > 0) ? (res.F_drag / res.F_total * 100.0) : 0.0;
    double rr_share   = (res.F_total > 0) ? (res.F_rolling / res.F_total * 100.0) : 0.0;
    std::cout << "\n  [FORCE BREAKDOWN]\n";
    separator();
    row("Aero drag share",             drag_share,          "%");
    row("Rolling resistance share",    rr_share,            "%");

    separator('=');
    std::cout << '\n';
}

// ─── SPEED SWEEP TABLE ───────────────────────────────────────

void printSpeedSweep(const VehicleParams& vp, const FlightCondition& base_fc,
                     double max_speed_kmh, int steps) {
    separator('=');
    std::cout << "  SPEED SWEEP  (0 → " << max_speed_kmh << " km/h)\n";
    separator('=');

    std::cout << std::left
              << std::setw(10) << "Speed"
              << std::setw(12) << "F_drag"
              << std::setw(12) << "F_roll"
              << std::setw(12) << "F_total"
              << std::setw(10) << "P_total"
              << std::setw(10) << "Mach"
              << std::setw(14) << "Reynolds(M)"
              << '\n';
    std::cout << std::left
              << std::setw(10) << "(km/h)"
              << std::setw(12) << "(N)"
              << std::setw(12) << "(N)"
              << std::setw(12) << "(N)"
              << std::setw(10) << "(kW)"
              << std::setw(10) << ""
              << std::setw(14) << "(×10⁶)"
              << '\n';
    separator();

    FlightCondition fc = base_fc;
    for (int i = 0; i <= steps; ++i) {
        double v_kmh = max_speed_kmh * i / steps;
        fc.vehicle_speed_ms = v_kmh / 3.6;
        AeroResult r = analyze(vp, fc);
        std::cout << std::fixed << std::setprecision(1)
                  << std::left
                  << std::setw(10) << v_kmh
                  << std::setw(12) << std::setprecision(1) << r.F_drag
                  << std::setw(12) << r.F_rolling
                  << std::setw(12) << r.F_total
                  << std::setw(10) << std::setprecision(2) << r.P_total
                  << std::setw(10) << std::setprecision(4) << r.mach
                  << std::setw(14) << std::setprecision(3) << (r.reynolds / 1e6)
                  << '\n';
    }
    separator('=');
    std::cout << '\n';
}