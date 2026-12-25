# TinyPhysics

A small, readable 2D rigid-body physics engine with a native C++ API, a C ABI for language bindings, a C# wrapper, and an interactive Dear ImGui sandbox.

**Platforms:** Windows and Linux. macOS is intentionally not a supported target.

## What it is

TinyPhysics is a compact learning-oriented engine, not a general-purpose game framework. It focuses on the core simulation loop and makes the result easy to inspect in the included desktop sandbox.

- 2D rigid bodies: circles and axis-aligned boxes
- Static and dynamic bodies
- Gravity, force and impulse application
- Collision detection and impulse-based response
- Restitution and friction
- Fixed-step simulation with a small accumulator
- C API and a .NET 8 C# wrapper
- Dear ImGui desktop sandbox (pause, step, reset, spawn bodies, inspect statistics)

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

## C# wrapper

Build the native library first, then:

```sh
dotnet build bindings/csharp/TinyPhysics.csproj
```

Set `TINYPHYSICS_NATIVE_PATH` to the built shared-library path if it is not in the platform's normal library search path. The wrapper intentionally exposes a small API; it is a starting point for applications, not a complete managed physics framework.

## Project layout

- `include/tinyphysics/` — public C++ API
- `src/` — simulation and C ABI implementation
- `app/` — Dear ImGui sandbox
- `bindings/csharp/` — .NET wrapper
- `tests/` — lightweight correctness tests

## License

MIT. Dear ImGui and GLFW are fetched from their respective upstream repositories and retain their own licenses.
