# TinyPhysics Roadmap

## Completed

- Circle-circle, box-box, and circle-box narrow-phase collision detection
- Collision manifold normal and penetration-depth generation
- Impulse-based restitution and Coulomb-style friction
- Static/dynamic body support and positional correction
- Gravity, force, and impulse integration
- Resting-contact and three-body stack regression coverage
- Boundary, reversed-order, embedded, coincident, and invalid-input physics tests
- C, C++ and C# project structure
- Ubuntu and Windows CI matrix for sandbox-enabled and sandbox-disabled builds
- Known tunneling and broad-phase limitations documented
- Spatial-hash broad phase with negative-coordinate support, deduplicated candidates, and large-body fallback
- Reproducible broad-phase benchmark target
- Angular state, torque, moment of inertia, and rotation integration
- Oriented box SAT collision detection and broad-phase rotated AABB bounds
- Angular collision impulses and frictional contact response
- Fixed-timestep accumulator API
- Collision filtering and contact reporting
- Body sleeping and waking
- C/C# rotational and engine API exposure
- Sandbox body selection, deletion, stress spawning, inspector, boundary, and contact-normal controls
- Reproducible broad-phase benchmark and Debug/Release/sanitizer CI coverage
- Fixed-timestep, filter, sleep, contact, C ABI, and C# API exposure
- Versioned JSON scene save/load and example scenes
- CMake install/export package and downstream consumer example
- C and C# integration coverage
- Sandbox body editing, scene controls, diagnostics, and rotated rendering
- Debug, Release, static, shared, sanitizer, and sandbox CI coverage
- Full Ubuntu and Windows CI rerun passed across Debug/Release and sandbox ON/OFF
- v1.0.0 tagged and published with source, AppImage, EXE, and Windows ZIP assets

## Current work
- Maintenance and future performance profiling

## Remaining work


### Phase Five — Performance
- Record stable benchmark hardware for final release notes
- Profile repeated solver allocations and cache locality

### Phase Six — Sandbox
- No critical remaining work identified; scene and demonstration scene expansion may continue

### Phase Seven — Testing and CI
- Randomized collision and broad-phase differential tests
- Additional long-duration and large-mass stress tests

## Known bugs

- None confirmed by the current regression suite.

## Test coverage gaps

- Randomized C API validation
- Very high-speed tunneling thresholds
- Large random generated collision configurations
- Full-platform hardware and Windows runtime validation remains CI/release dependent

## Architectural limitations

- Physics uses float state and a semi-implicit Euler integration step.
- Box-box and circle-box continuous collision detection is not implemented; circle-circle swept detection is available.
- Scene serialization is versioned JSON with a deliberately small body/world schema.
