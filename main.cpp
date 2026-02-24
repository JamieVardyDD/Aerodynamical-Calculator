// ============================================================
//  main.cpp — AeroCalc Interactive CLI
//  Build:  g++ -std=c++17 -O2 -Wall main.cpp aero.cpp -o aerocalc
//  Run:    ./aerocalc
// ============================================================

#include "aero.h"
#include <iostream>
#include <iomanip>
#include <string>
#include <limits>
#include <cmath>
#include <map>

// ─── VEHICLE PRESET LIBRARY ──────────────────────────────────
struct Preset
{
    std::string name;
    VehicleParams vp;
};

static const std::map<int, Preset> PRESETS = {
    {1, {"Economy Sedan (e.g. Toyota Corolla)", {0.28, 0.10, 2.10, 1250.0, 2.60, 0.012}}},
    {2, {"Sports Car (e.g. Porsche 911)", {0.29, -0.15, 1.90, 1450.0, 2.55, 0.011}}},
    {3, {"SUV / Crossover (e.g. Toyota RAV4)", {0.38, 0.20, 2.80, 2000.0, 2.85, 0.015}}},
    {4, {"Pickup Truck (e.g. Ford F-150)", {0.50, 0.30, 3.50, 2500.0, 3.30, 0.014}}},
    {5, {"Hypercar (e.g. Bugatti Chiron)", {0.25, -0.80, 1.80, 1995.0, 2.70, 0.010}}},
    {6, {"Formula 1 Car", {0.70, -3.00, 1.50, 800.0, 3.60, 0.020}}},
    {7, {"Motorcycle (sportbike)", {0.60, -0.05, 0.50, 250.0, 1.40, 0.010}}},
    {8, {"Semi Truck / HGV", {0.65, 0.40, 8.50, 18000.0, 5.80, 0.007}}},
};

// ─── HELPERS ─────────────────────────────────────────────────

void clearLine()
{
    std::cout << std::string(60, ' ') << '\r';
}

template <typename T>
T getInput(const std::string &prompt, T lo, T hi)
{
    T val;
    while (true)
    {
        std::cout << "  " << prompt << " [" << lo << " – " << hi << "]: ";
        std::cin >> val;
        if (std::cin.fail() || val < lo || val > hi)
        {
            std::cin.clear();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            std::cout << "  !! Out of range or invalid. Try again.\n";
        }
        else
        {
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            return val;
        }
    }
}

void printBanner()
{
    std::cout << R"(
╔══════════════════════════════════════════════════════════╗
║          A E R O C A L C  —  v1.0                       ║
║          Vehicle Aerodynamics Simulator                  ║
║                                                          ║
║  Physics: ISA Atmosphere · Prandtl-Glauert               ║
║           Sutherland Viscosity · Reynolds · Bernoulli    ║
╚══════════════════════════════════════════════════════════╝
)" << '\n';
}

void printMainMenu()
{
    std::cout << "  ┌─ MAIN MENU ───────────────────────────────────┐\n"
              << "  │  1. Quick analysis  (use a preset vehicle)    │\n"
              << "  │  2. Custom vehicle  (enter your own params)   │\n"
              << "  │  3. Speed sweep     (drag table 0→max speed)  │\n"
              << "  │  4. Top speed       (given drive power)       │\n"
              << "  │  5. Compare two vehicles at same speed        │\n"
              << "  │  0. Exit                                       │\n"
              << "  └───────────────────────────────────────────────┘\n"
              << "  Choice: ";
}

void printPresetMenu()
{
    std::cout << "\n  ┌─ VEHICLE PRESETS ──────────────────────────────┐\n";
    for (auto &[k, p] : PRESETS)
    {
        std::cout << "  │  " << k << ". " << std::left
                  << std::setw(45) << p.name << "│\n";
    }
    std::cout << "  └───────────────────────────────────────────────┘\n"
              << "  Choice: ";
}

VehicleParams choosePreset()
{
    printPresetMenu();
    int c = getInput<int>("", 1, (int)PRESETS.size());
    std::cout << "  → " << PRESETS.at(c).name << "\n\n";
    return PRESETS.at(c).vp;
}

VehicleParams enterCustomVehicle()
{
    VehicleParams vp;
    std::cout << "\n  Enter custom vehicle parameters:\n";
    vp.cd = getInput<double>("Drag coefficient Cd", 0.15, 1.50);
    vp.cl = getInput<double>("Lift coeff Cl (neg=downforce)", -3.0, 1.0);
    vp.frontal_area = getInput<double>("Frontal area A [m²]", 0.30, 10.0);
    vp.mass = getInput<double>("Vehicle mass [kg]", 100.0, 50000.0);
    vp.wheelbase = getInput<double>("Wheelbase / ref length [m]", 0.5, 8.0);
    vp.crr = getInput<double>("Rolling resistance Crr", 0.003, 0.10);
    return vp;
}

FlightCondition enterConditions()
{
    FlightCondition fc;
    std::cout << "\n  Enter flight / atmospheric conditions:\n";
    fc.altitude_m = getInput<double>("Altitude [m ASL]", 0.0, 11000.0);
    fc.temp_offset_K = getInput<double>("ISA temperature deviation [K]", -40.0, 50.0);
    double v_kmh = getInput<double>("Vehicle speed [km/h]", 0.0, 1000.0);
    fc.vehicle_speed_ms = v_kmh / 3.6;
    double w_kmh = getInput<double>("Headwind speed [km/h, + = opposing]", -100.0, 100.0);
    fc.headwind_ms = w_kmh / 3.6;
    return fc;
}

// ─── MENU HANDLERS ───────────────────────────────────────────

void doQuickAnalysis()
{
    VehicleParams vp = choosePreset();
    FlightCondition fc = enterConditions();
    try
    {
        AeroResult res = analyze(vp, fc);
        printReport(vp, fc, res);
    }
    catch (std::exception &e)
    {
        std::cerr << "  ERROR: " << e.what() << '\n';
    }
}

void doCustomAnalysis()
{
    VehicleParams vp = enterCustomVehicle();
    FlightCondition fc = enterConditions();
    try
    {
        AeroResult res = analyze(vp, fc);
        printReport(vp, fc, res);
    }
    catch (std::exception &e)
    {
        std::cerr << "  ERROR: " << e.what() << '\n';
    }
}

void doSpeedSweep()
{
    std::cout << "\n  Choose vehicle:\n"
              << "  1. Preset   2. Custom\n  Choice: ";
    int c = getInput<int>("", 1, 2);
    VehicleParams vp = (c == 1) ? choosePreset() : enterCustomVehicle();

    double alt = getInput<double>("Altitude [m]", 0.0, 11000.0);
    double temp = getInput<double>("ISA temp offset [K]", -40.0, 50.0);
    double maxV = getInput<double>("Max speed [km/h]", 10.0, 1000.0);
    int steps = getInput<int>("Number of steps", 5, 50);

    FlightCondition fc;
    fc.altitude_m = alt;
    fc.temp_offset_K = temp;
    fc.vehicle_speed_ms = 0.0;
    fc.headwind_ms = 0.0;

    try
    {
        printSpeedSweep(vp, fc, maxV, steps);
    }
    catch (std::exception &e)
    {
        std::cerr << "  ERROR: " << e.what() << '\n';
    }
}

void doTopSpeed()
{
    std::cout << "\n  Choose vehicle:\n"
              << "  1. Preset   2. Custom\n  Choice: ";
    int c = getInput<int>("", 1, 2);
    VehicleParams vp = (c == 1) ? choosePreset() : enterCustomVehicle();

    double alt = getInput<double>("Altitude [m]", 0.0, 11000.0);
    double power = getInput<double>("Drive power [kW]", 1.0, 5000.0);

    try
    {
        double v_ms = estimateTopSpeed(vp, alt, power * 1000.0);
        double v_kmh = v_ms * 3.6;
        double v_mph = v_ms * 2.23694;

        std::cout << "\n  ┌─ TOP SPEED ESTIMATE ──────────────────────────┐\n";
        std::cout << "  │  Power:       " << std::setw(8) << power << " kW"
                  << std::string(28, ' ') << "│\n";
        std::cout << "  │  Top speed:   " << std::fixed << std::setprecision(1)
                  << std::setw(8) << v_kmh << " km/h"
                  << "  (" << std::setw(6) << v_mph << " mph)" << "│\n";
        std::cout << "  │              " << std::setw(8) << v_ms
                  << " m/s" << std::string(29, ' ') << "│\n";

        // Print aero state at top speed
        FlightCondition fc;
        fc.altitude_m = alt;
        fc.temp_offset_K = 0;
        fc.vehicle_speed_ms = v_ms;
        fc.headwind_ms = 0;
        AeroResult r = analyze(vp, fc);
        std::cout << "  │  Mach at top: " << std::setw(8) << std::setprecision(4)
                  << r.mach << std::string(28, ' ') << "│\n";
        std::cout << "  │  Drag force:  " << std::setw(8) << std::setprecision(1)
                  << r.F_drag << " N" << std::string(32, ' ') << "│\n";
        std::cout << "  └───────────────────────────────────────────────┘\n\n";
    }
    catch (std::exception &e)
    {
        std::cerr << "  ERROR: " << e.what() << '\n';
    }
}

void doCompare()
{
    std::cout << "\n  ── Vehicle A ──\n";
    std::cout << "  1. Preset   2. Custom\n  Choice: ";
    int cA = getInput<int>("", 1, 2);
    VehicleParams vpA = (cA == 1) ? choosePreset() : enterCustomVehicle();

    std::cout << "\n  ── Vehicle B ──\n";
    std::cout << "  1. Preset   2. Custom\n  Choice: ";
    int cB = getInput<int>("", 1, 2);
    VehicleParams vpB = (cB == 1) ? choosePreset() : enterCustomVehicle();

    FlightCondition fc = enterConditions();

    try
    {
        AeroResult rA = analyze(vpA, fc);
        AeroResult rB = analyze(vpB, fc);

        auto pct_diff = [](double a, double b) -> double
        {
            return b > 0 ? ((a - b) / b * 100.0) : 0.0;
        };

        std::cout << "\n  ┌─ COMPARISON ──────────────────────────────────────────────┐\n"
                  << "  │  " << std::left
                  << std::setw(22) << "Parameter"
                  << std::setw(16) << "Vehicle A"
                  << std::setw(16) << "Vehicle B"
                  << std::setw(12) << "A vs B"
                  << "│\n";
        std::string sep60(60, '-');
        std::cout << "  ├─" << sep60 << "┤\n";

        auto cmpRow = [&](const std::string &label, double a, double b,
                          const std::string &unit, int prec = 1)
        {
            double diff = pct_diff(a, b);
            std::string arrow = diff < 0 ? "▼" : (diff > 0 ? "▲" : "=");
            std::cout << "  │  " << std::left
                      << std::setw(22) << label
                      << std::fixed << std::setprecision(prec)
                      << std::setw(10) << a << std::setw(6) << unit
                      << std::setw(10) << b << std::setw(6) << unit
                      << arrow << " " << std::setprecision(1) << std::abs(diff) << "%"
                      << std::string(3, ' ') << "│\n";
        };

        cmpRow("Drag Force [N]", rA.F_drag, rB.F_drag, "N");
        cmpRow("Rolling Res [N]", rA.F_rolling, rB.F_rolling, "N");
        cmpRow("Total Force [N]", rA.F_total, rB.F_total, "N");
        cmpRow("Power drag [kW]", rA.P_drag, rB.P_drag, "kW");
        cmpRow("Total pwr [kW]", rA.P_total, rB.P_total, "kW");
        cmpRow("Mach number", rA.mach, rB.mach, "", 4);
        cmpRow("Reynolds [M]", rA.reynolds / 1e6, rB.reynolds / 1e6, "M");
        cmpRow("Downforce [N]", -rA.F_lift, -rB.F_lift, "N");

        std::cout << "  └────────────────────────────────────────────────────────────┘\n\n";
    }
    catch (std::exception &e)
    {
        std::cerr << "  ERROR: " << e.what() << '\n';
    }
}

// ─── MAIN ────────────────────────────────────────────────────

int main()
{
    printBanner();

    while (true)
    {
        printMainMenu();
        int choice;
        std::cin >> choice;
        if (std::cin.fail())
        {
            std::cin.clear();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            continue;
        }
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        std::cout << '\n';

        switch (choice)
        {
        case 1:
            doQuickAnalysis();
            break;
        case 2:
            doCustomAnalysis();
            break;
        case 3:
            doSpeedSweep();
            break;
        case 4:
            doTopSpeed();
            break;
        case 5:
            doCompare();
            break;
        case 0:
            std::cout << "  Goodbye.\n\n";
            return 0;
        default:
            std::cout << "  Invalid choice.\n";
        }
    }
}