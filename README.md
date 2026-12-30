# DynamicAeroSIM

[![CMake Build & Test](https://github.com/ANSystemTech/DynamicAeroSIM/actions/workflows/cmake.yml/badge.svg)](https://github.com/ANSystemTech/DynamicAeroSIM/actions/workflows/cmake.yml)

A 6-Degree-of-Freedom rigid-body atmpospheric flight and hypersonic rentry simulator written from scratch 
in C++23 with no external dependencies and a custom built math libary.

DynamicAeroSIM uses a adaptive RK45 numerical integrator, has multi layer planetery atmospheres,
Mach 0-15 compressibility drag, aerodynamic lift and a CSV telemtry export.

## Simulation Telemetry (Mach 10 Penetrator — Earth)

| Trajectory Profile (`pos_y` vs. `pos_x`) | Mach Number vs. Time (`mach_m` vs. `time_s`) |
| :---: | :---: |
| ![Trajectory Profile](docs/altitude-downrange.png) | ![Mach Number vs Time](docs/mach-time.png) |
| **Aerodynamic Load (`g_force` vs. `time_s`)** | **Barometric Air Density (`air_density` vs. `time_s`)** |
| ![G-Force Load](docs/g_force-time.png) | ![Air Density](docs/airdensity-time.png) |

