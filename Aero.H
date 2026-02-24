#pragma once

// ============================================================
//  AeroCalc — Vehicle Aerodynamics Calculator
//  Physics: ISA atmosphere, Bernoulli, Prandtl-Glauert,
//           Sutherland viscosity, Reynolds number, downforce
// ============================================================

#include <cmath>
#include <string>

// ─── CONSTANTS ──────────────────────────────────────────────
namespace Phys {
    constexpr double g        = 9.80665;     // m/s²
    constexpr double R_air    = 287.058;     // J/(kg·K)
    constexpr double gamma_air= 1.4;         // specific heat ratio air
    constexpr double T0       = 288.15;      // K  ISA sea-level temp
    constexpr double P0       = 101325.0;    // Pa ISA sea-level pressure
    constexpr double L        = 0.0065;      // K/m tropospheric lapse rate
    constexpr double mu0      = 1.716e-5;    // Pa·s ref dynamic viscosity
    constexpr double T_suth   = 273.15;      // K  Sutherland ref temp
    constexpr double S_suth   = 110.4;       // K  Sutherland constant
}

// ─── STRUCTS ────────────────────────────────────────────────

struct Atmosphere {
    double T;       // Temperature [K]
    double P;       // Pressure [Pa]
    double rho;     // Density [kg/m³]
    double a;       // Speed of sound [m/s]
    double mu;      // Dynamic viscosity [Pa·s]
};

struct VehicleParams {
    double cd;          // Drag coefficient [-]
    double cl;          // Lift coefficient [-] (negative = downforce)
    double frontal_area;// Frontal area [m²]
    double mass;        // Mass [kg]
    double wheelbase;   // Wheelbase / ref length [m]
    double crr;         // Rolling resistance coefficient [-]
};

struct FlightCondition {
    double altitude_m;      // [m] ASL
    double temp_offset_K;   // [K] deviation from ISA
    double vehicle_speed_ms;// [m/s]
    double headwind_ms;     // [m/s] positive = opposing motion
};

struct AeroResult {
    // Forces [N]
    double F_drag;
    double F_lift;          // positive = lift, negative = downforce
    double F_rolling;
    double F_total;

    // Power [kW]
    double P_drag;
    double P_total;

    // Dimensionless
    double mach;
    double reynolds;
    double cd_corrected;    // Cd after Prandtl-Glauert correction

    // Atmosphere state
    double dynamic_pressure; // q [Pa]
    Atmosphere atmo;
};

// ─── FUNCTION DECLARATIONS ───────────────────────────────────

/// Compute ISA atmosphere at a given altitude with optional temp offset
Atmosphere computeISA(double altitude_m, double temp_offset_K = 0.0);

/// Dynamic viscosity via Sutherland's law
double sutherlandViscosity(double T_K);

/// Prandtl-Glauert compressibility correction factor (applies to Cd, Cl)
double prandtlGlauertFactor(double mach);

/// Full aerodynamic analysis
AeroResult analyze(const VehicleParams& vp, const FlightCondition& fc);

/// Estimate drag at top speed given available drive power [W]
double estimateTopSpeed(const VehicleParams& vp, double altitude_m,
                        double drive_power_W, double tol = 0.01);

/// Print a formatted result report to stdout
void printReport(const VehicleParams& vp, const FlightCondition& fc,
                 const AeroResult& res);

/// Print drag vs speed table (0 to max_speed_kmh)
void printSpeedSweep(const VehicleParams& vp, const FlightCondition& fc,
                     double max_speed_kmh, int steps = 20);