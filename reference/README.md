# Compare trajectories with Rapier

[Project overview](../README.md) · [Quick start](../README.md#try-it-locally)

Run the comparison from the source checkout.

```sh
npm ci
npm run test:reference
```

The script runs the native solver alongside [Rapier's official JavaScript bindings](https://rapier.rs/docs/user_guides/javascript/rigid_bodies/). Each world starts with the same shapes, masses, gravity, poses, velocities and impulses. Rapier uses locked rotations, active bodies and the [average rule for friction and restitution](https://rapier.rs/docs/user_guides/javascript/colliders/). Its WebAssembly package is a development dependency.

For every sampled moving body, the script compares all three position and velocity components. It checks that each value is finite and reports the largest absolute difference by scenario. The limits below apply to each axis.

| Scenario | Rate | Position limit | Speed component limit |
| --- | ---: | ---: | ---: |
| Free fall with initial velocity | 240 Hz | 20 mm | 0.0002 m/s |
| First bounce and return | 240 Hz | 50 mm | 0.08 m/s |
| Two spheres with a 1:3 mass ratio | 240 Hz | 20 mm | 0.0002 m/s |
| Sphere against a wall at 45° | 240 Hz | 25 mm | 0.0002 m/s |
| Diagonal slide to rest | 240 Hz | 15 mm | 0.002 m/s |
| Three boxes stacked for five seconds | 60 Hz | 3 mm | 0.003 m/s |
| Moving kinematic box pushing a crate | 60 Hz | 2 mm | 0.0002 m/s |

Impacts are sampled before and after contact. A one-step shift in contact time can move a sphere traveling at 4 m/s by 17 mm at 240 Hz. The bounce also includes gravity during that interval. The slide and stack checks use tighter position limits to measure friction and sustained contact.

A local run against `@dimforge/rapier3d-compat` 0.21.0 passed all 258 comparisons. The largest position difference was 24.9 mm or less along one axis after the oblique wall impact. The largest velocity difference was 0.024 m/s or less along one axis during the first bounce. The three-box stack stayed within 0.45 mm per position component at every checkpoint.
