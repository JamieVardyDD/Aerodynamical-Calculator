# AeroCalc — Vehicle Aerodynamics Calculator (C++)

A physically accurate command-line aerodynamics simulator for vehicles.

## Physics Models

| Model | Description |
|---|---|
| **ISA Atmosphere** | Barometric formula for ρ, P, T, a across 0–11 000 m altitude |
| **Sutherland's Law** | Temperature-dependent dynamic viscosity μ(T) |
| **Bernoulli / Drag** | `F_drag = ½·ρ·v²·Cd·A` |
| **Prandtl-Glauert** | Compressibility correction on Cd & Cl for Ma > 0.3 |
| **Wave drag** | Simplified divergence model near Ma ~0.85 |
| **Reynolds Number** | `Re = ρ·v·L / μ` using corrected ρ and μ |
| **Lift / Downforce** | `F_lift = ½·ρ·v²·Cl·A` (Cl < 0 = downforce) |
| **Rolling Resistance** | `F_rr = Crr · (mg − F_lift)` — downforce increases Fn |
| **Top speed solver** | Bisection method for P_drive = F_total × v |

## Project Structure

```
aero_calc/
├── aero.h          # Structs, constants, function declarations
├── aero.cpp        # Physics implementation
├── main.cpp        # Interactive CLI
├── CMakeLists.txt  # CMake build
└── .vscode/
    └── tasks.json  # VS Code build tasks
```

## Build & Run

### Option 1 — VS Code (Recommended)
1. Open the `aero_calc/` folder in VS Code
2. Press **Ctrl+Shift+B** → Select **"Build AeroCalc (g++)"**
3. Open a terminal and run `./aerocalc`

Or use **"Build & Run AeroCalc"** task to do both in one step.

### Option 2 — Terminal (g++)
```bash
cd aero_calc
g++ -std=c++17 -O2 -Wall -o aerocalc main.cpp aero.cpp
./aerocalc
```

### Option 3 — CMake
```bash
cd aero_calc
mkdir build && cd build
cmake ..
cmake --build .
./aerocalc
```

**Requirements:** g++ with C++17 support (GCC 7+, Clang 5+, MSVC 2017+)

## Features

- **Quick Analysis** — Pick a preset (Sedan, Sports, SUV, F1, etc.) and analyze at any speed
- **Custom Vehicle** — Enter your own Cd, Cl, frontal area, mass, wheelbase, Crr
- **Speed Sweep** — Print a table of drag, rolling resistance, power vs speed
- **Top Speed** — Given engine power, calculate maximum speed via bisection solver
- **Vehicle Comparison** — Side-by-side diff of two vehicles at the same condition

## Example Output (Speed Sweep, Sports Car, 0–250 km/h)

```
Speed     F_drag      F_roll      F_total     P_total   Mach      Reynolds(M)
(km/h)    (N)         (N)         (N)         (kW)
────────────────────────────────────────────────────────────────────────
0.0       0.0         150.0       150.0       0.00      0.0000    0.000
50.0      86.2        148.7       234.9       3.26      0.0407    2.083
100.0     344.8       147.3       492.1       13.67     0.0813    4.166
150.0     775.7       145.0       920.7       38.36     0.1220    6.249
200.0     1378.1      141.8       1519.9      84.44     0.1627    8.332
250.0     2153.3      137.6       2290.9      159.09    0.2033    10.415
```