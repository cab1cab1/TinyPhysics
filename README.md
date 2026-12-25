# TinyPhysics

A small, readable 2D rigid-body physics engine with a native C++ API, a C ABI for language bindings, a C# wrapper, and an interactive Dear ImGui sandbox.

**Platforms:** Windows and Linux. macOS is intentionally not a supported target.

## What it is

TinyPhysics is a compact learning-oriented engine, not a general-purpose game framework. It focuses on the core simulation loop and makes the result easy to inspect in the included desktop sandbox.

- 2D rigid bodies: circles and axis-aligned boxes
- Rotational dynamics: angle, angular velocity, torque, moment of inertia, and oriented boxes
- Static and dynamic bodies
- Gravity, force and impulse application
- Collision detection and impulse-based response
- Restitution and friction
- Fixed-step simulation with a small accumulator
- Spatial-hash broad phase and collision filtering
- Sleeping, waking, contact reporting, fixed-timestep accumulation
- C API and a .NET 8 C# wrapper
- Dear ImGui desktop sandbox (pause, step, reset, stress spawning, body selection/inspection/deletion, boundaries, contact normals)

Rendering is deliberately kept out of the physics library. The sandbox uses OpenGL through GLFW and Dear ImGui; applications are free to use another renderer.

## Build requirements

- CMake 3.20+
- C++20 compiler (GCC 11+, Clang 14+, or MSVC 2022)
- Git (CMake FetchContent downloads GLFW and Dear ImGui)
- OpenGL development libraries
- .NET 8 SDK (only for the C# example)

### Linux

On Debian/Ubuntu:

```sh
sudo apt install build-essential cmake git libgl1-mesa-dev xorg-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/tinyphysics_sandbox
```

On Arch Linux:

```sh
sudo pacman -S --needed base-devel cmake git mesa
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/tinyphysics_sandbox
```

### Windows

Open a Visual Studio 2022 Developer PowerShell:

```powershell
cmake -S . -B build -A x64
cmake --build build --config Release
.\build\Release\tinyphysics_sandbox.exe
```

If CMake cannot find OpenGL, install the graphics components from the Visual Studio Installer and update your graphics driver.

## Tests

```sh
cmake -S . -B build -DTINYPHYSICS_BUILD_SANDBOX=OFF
cmake --build build -j
ctest --test-dir build --output-on-failure
```

The physics regression executable also compiles directly when CMake is unavailable:

```sh
g++ -std=c++20 -Iinclude src/physics.cpp src/c_api.cpp tests/test_physics.cpp -o tinyphysics_tests
./tinyphysics_tests
```

## CMake options

| Option | Default | Purpose |
|---|---:|---|
| `TINYPHYSICS_BUILD_SANDBOX` | ON | Build the Dear ImGui sandbox |
| `TINYPHYSICS_BUILD_TESTS` | ON | Build unit and integration tests |
| `TINYPHYSICS_BUILD_SHARED` | ON | Build shared instead of static library |
| `TINYPHYSICS_BUILD_BENCHMARKS` | OFF | Build the reproducible benchmark executable |

## Installation and downstream use

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
cmake --install build --prefix /opt/tinyphysics
```

Downstream CMake projects can use:

```cmake
find_package(TinyPhysics 1.0 REQUIRED)
target_link_libraries(my_app PRIVATE TinyPhysics::TinyPhysics)
```

A complete minimal project is provided in `examples/downstream/`.

## Benchmarks

Configure and build the optional benchmark executable:

```sh
cmake -S . -B build-bench -DTINYPHYSICS_BUILD_SANDBOX=OFF -DTINYPHYSICS_BUILD_BENCHMARKS=ON
cmake --build build-bench --config Release
./build-bench/tinyphysics_benchmarks
```

The benchmark reports world construction and simulation time for a reproducible grid of circles, so releases can be compared with the same body count and fixed timestep.

## C++ API example

```cpp
#include "tinyphysics/physics.hpp"

tp::World world({{0, -9.81f}, 8});
auto floor = world.createBox({0, -5}, {10, 1}, 1, true);
auto ball = world.createCircle({0, 2}, 0.5f);

world.applyImpulse(ball, {3, 0});
world.step(1.0f / 120.0f);
```

Bodies also expose angle, angular velocity, torque, moment of inertia, and inverse inertia. Use `setAngle`, `applyTorque`, and `World::step` for rotational simulation:

```cpp
auto box = world.createBox({0, 1}, {0.5f, 0.25f});
world.setAngle(box, 0.35f);
world.applyTorque(box, 2.0f);
```

## C API example

```c
#include <tinyphysics/c_api.h>

tp_world *world = tp_world_create(0.0f, -9.81f);
uint32_t floor = tp_world_create_box(world, 0, -2, 4, 0.5f, 1, 1);
uint32_t ball = tp_world_create_circle(world, 0, 1, 0.5f, 1, 0);
tp_world_apply_impulse(world, ball, 2, 0);
tp_world_advance(world, 1.0f / 60.0f);
tp_world_destroy(world);
(void)floor;
```

The C API is declared in `include/tinyphysics/c_api.h`. The C# wrapper in `bindings/csharp/` mirrors world creation, gravity, body creation, stepping, fixed accumulation, filtering, sleeping, contact reporting, and body-state inspection.

## Known limitations

- Collision detection is discrete. Fast bodies can tunnel through thin geometry when the time step is larger than the distance traveled between steps.
- Continuous collision detection is not implemented for box-box or circle-box contact paths; circle-circle swept detection is implemented.
- Scene serialization is a versioned JSON format and does not support arbitrary custom properties or assets.
- Invalid public body fields are sanitized where practical; NaN and infinite positions/velocities may be reset during simulation.

## C# wrapper

Build the native library first, then:

```sh
dotnet build bindings/csharp/TinyPhysics.csproj
```

Set `TINYPHYSICS_NATIVE_PATH` to the built shared-library path if it is not in the platform's normal library search path. The wrapper intentionally exposes a small API; it is a starting point for applications, not a complete managed physics framework.

## Scene format

Scenes are UTF-8 JSON files with format version `1`. They save world gravity, solver iteration count, fixed timestep, and body shape, position, velocity, geometry, mass, material, angle, angular velocity, static/sleeping state, and collision filtering. Example scenes are in `scenes/`.

Malformed files, unsupported format versions, missing bodies, and non-finite values are rejected or sanitized according to the `World::loadScene` rules.

## Sandbox

Run `tinyphysics_sandbox` to pause, step, reset, adjust gravity and solver settings, spawn stress scenes, select/delete/edit bodies, and visualize boundaries and contact normals. Scene save/load uses the path entered in the controls panel.

## Project layout

- `include/tinyphysics/` — public C++ API
- `src/` — simulation and C ABI implementation
- `app/` — Dear ImGui sandbox
- `bindings/csharp/` — .NET wrapper
- `tests/` — lightweight correctness tests

## License

MIT. Dear ImGui and GLFW are fetched from their respective upstream repositories and retain their own licenses.
