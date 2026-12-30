# DynamicAeroSIM

[![CMake Build & Test](https://github.com/ANSystemTech/DynamicAeroSIM/actions/workflows/cmake.yml/badge.svg)](https://github.com/ANSystemTech/DynamicAeroSIM/actions/workflows/cmake.yml)

A 6-Degree-of-Freedom rigid-body atmospheric flight and hypersonic reentry simulator written from scratch 
in C++23 with no external dependencies and a custom built math library.

DynamicAeroSIM uses a adaptive RK45 numerical integrator, has multi layer planetary atmospheres,
Mach 0-15 compressibility drag, aerodynamic lift and a CSV telemetry export.

## Simulation Telemetry (Mach 10 Penetrator — Earth)

| Trajectory Profile (`pos_y` vs. `pos_x`) | Mach Number vs. Time (`mach_m` vs. `time_s`) |
| :---: | :---: |
| ![Trajectory Profile](docs/altitude-downrange.png) | ![Mach Number vs Time](docs/mach-time.png) |
| **Aerodynamic Load (`g_force` vs. `time_s`)** | **Barometric Air Density (`air_density` vs. `time_s`)** |
| ![G-Force Load](docs/g_force-time.png) | ![Air Density](docs/airdensity-time.png) |

## Key Features

### Numeric Solver and Physics Core

• Adaptive RK45 integrator: 7-stage, 5th order Runge-Kutta solver with embedded 4th order local truncation error
estimation, dynamic step size throttling, and near ground precision clamping.

• Custom C++23 Math library: Built from scratch with `constexpr` and `noexcept` guarantees - supporting unit
quaternion kinematics, 3x3 world-rotated inertia tensors and Euler's gyroscopic torque.

• Composite Rigid-body presets: Built in mass, volume-partitioned inertia, and calculations 
for spheres, flat planes, cylinders, cubes, and cone-cylinder renetry bodies.

### Atmospheric & Aerodynamic Modeling

• Multi layer Planetary atmospheres:

   • Earth: 7 layer US Standard Atmosphere (0km-86km) having pressure, temperature, air density
	 and altitude dependent wind profiles.

   • Mars: Multi layer atmosphere up to 120km with accurate Martian gravity

   • Custom Planets: Full user configurable gravity, planet radius, 
	 gas constants, and up to 20 atmospheric layers.

• Mach 0-15 Compressibility Drag & Lift:

   • Local speed of sound and Mach number calculation

   • Continuous transonic wave-drag spike (centered at around Mach 1.15) transitioning
   to a Newtonian hypersonic plateau.

   • 3D body projected cross-sectional area and angle-of-attack aerodynamic lift,
   center of pressure torque, and aerodynamic rotational damping.


### Telemetry and Verification

• 26 Column CSV telemetry export: Logs time, 3D position, velocity, speed, acceleration, G-Force load,
quaternion orientation, angular velocity, air density, temperature, pressure, Mach number, 
effective drag coefficient and adaptive RK45 timestep (dt).

• Automated CTest Verification suite: Validates quaternion/rotation matrix equivalence, 
vacuum mechanical energy conservation, analytical terminal velocity convergence, and standard atmospheric
speed of sound.



## Quick-Start Scenarios

Running the executable presents four one-keypress showcase presets alongside a full custom setup mode:
1. Hypersonic Tungsten Penetrator (Earth): 7,756 kg cone-cylinder rod released 
   at 42 km altitude at Mach 10+ (3,430 m/s), demonstrating spin stabilization, 
   tropopause speed-of-sound inversion, and ~30 GJ kinetic energy impact.

2. Mars Lifting Entry Capsule (Mars): 1,200 kg blunt cone-cylinder aeroshell
   entering Mars's upper CO₂ atmosphere at 60 km 
   with a 45° pitch attitude for an aerodynamic glide.

3. Tumbling Flat Plate in Jet Stream (Earth): Asymmetric 15 kg plate dropped through
   an 11 km jet stream with 3-axis initial spin, showcasing 6-DOF gyroscopic precession
   and cross-flow drag.

4. High-Altitude Research Sphere (Earth): 50 kg sphere dropped from 75 km
   in calm air to cleanly isolate acceleration through
   Mach 1.15 wave drag down to subsonic terminal velocity.

5. Custom Simulation: Full manual configuration of planet parameters,
   atmospheric layers, wind vector, body geometry,
   initial state, and Euler attitude angles (pitch, yaw, roll).


## Build & Run

### Prerequisites for compiling from source

• A C++23 capable compiler

• CMake 3.16+

### Building from source

	git clone https://github.com/ANSystemTech/DynamicAeroSIM.git
	cd DynamicAeroSIM

	cmake -B build -DCMAKE_BUILD_TYPE=Release
	cmake --build build --config Release


### Running the simulator

• Windows: 

	out\build\x64-release\DynamicAeroSIM.exe

• Linux

	./build/DynamicAeroSIM


### Downloading pre built binary

• Click releases and select the latest release. Then double click the .exe to run

## Running automated Verification tests

	ctest --test-dir build -C Release --output-on-failure


## License

This project is licensed under the MIT license. See the license file for more details.