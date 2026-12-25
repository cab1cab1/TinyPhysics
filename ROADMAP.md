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

## Current work
- Final verification of the committed implementation and CI matrix

## Remaining work


### Phase Five — Performance
- Add allocation and cache-locality profiling
- Optimize candidate storage and repeated solver allocation
- Measure larger body-count scenes on recorded hardware

### Phase Six — Sandbox
- Body selection, deletion, and inspection
- Pausing, stepping, gravity and solver controls
- Contact normal and boundary visualization
- Stress scenes and scene save/load

### Phase Seven — Testing and CI
- Add sanitizer configurations
- Expand debug/release and sandbox matrix coverage
- Add C API and C# binding tests

## Known bugs

- None confirmed by the current regression suite.

## Test coverage gaps

- C and C# API behavior
- C and C# API behavior (basic native coverage; bindings need an external-language test harness)
- Very high-speed tunneling thresholds
- Large random generated collision configurations
- Sanitizer and optimized-build runs in the local environment

## Architectural limitations

- Physics uses float state and a semi-implicit Euler integration step.
- No continuous collision detection or scene serialization.
