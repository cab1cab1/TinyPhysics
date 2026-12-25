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

## Current work


## Remaining work


### Phase Three — Rotational physics
- Angular velocity, acceleration, torque, inertia, and rotation integration
- Oriented boxes
- Angular collision impulses and friction
- Rotational regression coverage

### Phase Four — Engine API
- Fixed-timestep accumulator API
- Material and collision-filter configuration
- Collision events/callbacks
- Sleeping and waking
- Better C ABI error reporting and body lookup

### Phase Five — Performance
- Profile narrow and broad phases
- Reproducible body-count benchmarks
- Reduce allocations and improve cache locality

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
- Very high-speed tunneling thresholds
- Large random generated collision configurations
- Sanitizer and optimized-build runs in the local environment

## Architectural limitations

- Narrow phase is called for every body pair until Phase Two is implemented.
- Physics uses float state and a semi-implicit Euler integration step.
- No continuous collision detection, broad phase, sleeping, rotation, or oriented geometry yet.
