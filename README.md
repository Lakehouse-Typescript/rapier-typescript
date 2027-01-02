# Rapier TypeScript - Simulate 3D collisions, friction and rigid body motion

Simulate bouncing balls, sliding crates and moving platforms in Node.js or a browser. Each 3D body keeps its orientation during a step. This independent TypeScript library runs synchronously and has zero runtime dependencies.

Node.js 20+ · [Quick start](#try-it-locally) · [Install from source](#install-from-source) · [Compare two collisions](#compare-two-collisions) · [Bodies and movement](#bodies-and-movement) · [Reference checks](#reference-checks) · [Ecosystem](https://github.com/Lakehouse-Typescript/lakehouse-ecosystem-docs) · [Apache 2.0](LICENSE)

## Try it locally

From the repository root, run the [crates demo](examples/crates.mjs). It launches a ball into a stack of three crates and prints their positions every quarter second.

```sh
npm ci
npm run demo
```

After two seconds, the bottom crate has moved 0.40 meters along the x-axis. The two crates above it have each moved 0.12 meters.

## Drop a ball

Save this as `drop.mjs` in the repository root and run `node drop.mjs`. Let the ball settle for 120 steps, then give it an upward impulse.

```js
import { PhysicsWorld } from "rapier-typescript"

const world = new PhysicsWorld({ gravity: [0, 0, -9.81], timestep: 1 / 60 })
world.createBody({
  type: "fixed",
  shape: { type: "box", halfExtents: [10, 10, 0.5] },
  position: [0, 0, -0.5],
})
const ball = world.createBody({
  shape: { type: "sphere", radius: 0.25 },
  position: [0, 0, 2],
  mass: 2,
})
world.step(120)
console.log(ball.position[2].toFixed(2)) // 0.25
console.log(world.contacts[0].impulse.toFixed(3)) // 0.327
ball.applyImpulse([0, 0, 8])
world.step()
console.log(ball.velocity[2].toFixed(3)) // 3.837
```

At rest, the ball’s center sits one radius (0.25 meters) above the floor. After the impulse, its upward velocity is 3.837 meters per second.

Positions are centers in meters. Use kilograms for mass, seconds for time and radians for yaw about Z. Positive yaw turns +X toward +Y. The default gravity points down along Z.

## Bodies and movement

Create bodies with `world.createBody(options)`. Supply a sphere with a positive radius or a box with three positive half extents. Each body holds its orientation during a step. Set `body.yaw` between steps to turn a box.

| Type | Movement | Example |
| --- | --- | --- |
| `dynamic` (default) | Gravity, impulses and contact forces change velocity | A ball or crate |
| `kinematic` | The supplied velocity moves the body and pushes dynamic bodies | A player collider or platform |
| `fixed` | Stays at its authored position | A wall or floor |

- `position` and `velocity` are mutable triples that start at `[0, 0, 0]`. The world copies the initial vectors and shape dimensions.
- A dynamic body starts with a mass of 1 kg by default. `applyImpulse([x, y, z])` adds momentum in newton-seconds at its center of mass.
- Set `body.enabled = false` to pause movement and collisions, then set it to `true` to resume. `world.removeBody(body)` detaches the body permanently.

For a player collider, set each velocity component to `(target - current) / world.timestep` before stepping. This lets the player push nearby bodies along its path. Use `body.position` directly for a teleport.

## Range finding

Use `castRay` to measure clearance from a vehicle or locate an object under a pointer. The ray uses the current positions and orientations, including edits made between steps.

```js
import { PhysicsWorld } from "rapier-typescript"

const world = new PhysicsWorld()
const car = world.createBody({ type: "kinematic", shape: { type: "box", halfExtents: [2, 1, 0.5] } })
world.createBody({ type: "fixed", shape: { type: "sphere", radius: 1 }, position: [-8, 0, 0] })
const hit = world.castRay(car.position, [-1, 0, 0], 20, { exclude: car })
console.log(hit?.distance) // 7
```

The sphere’s center is 8 meters away. Its radius is 1 meter, so the ray hits the surface at 7 meters.

Pass a nonzero direction and a finite range of zero or more meters. The world normalizes the direction and returns the nearest enabled body, distance, point and outward normal. A ray that starts inside or on a shape has distance zero and a zero normal. A clear ray returns `null`.

## Material response and contacts

Friction defaults to 0.5. Restitution runs from 0 for an inelastic contact to 1 for a fully elastic impact. The default is 0. Each pair uses the average of the two values for each material property. The solver limits the friction impulse on the tangent plane and treats low-speed impacts as resting contact.

`world.step(count)` advances a whole number of fixed steps and returns the world. The default is one step of 1/60 second. Inspect `world.time`, `world.bodies` and `world.contacts` afterwards. The contact list represents the final fixed step, including brief impacts during its internal subdivisions.

| Contact field | Meaning |
| --- | --- |
| `a`, `b` | Participating bodies in creation order, including at least one dynamic body |
| `normal` | Unit vector from `a` toward `b` at the latest contact |
| `penetration` | Largest measured overlap in meters before correction |
| `impulse` | Normal impulse summed across subdivisions in newton seconds |

## Solver settings

Use `new PhysicsWorld({ timestep: 1 / 120, iterations: 24, maxSubsteps: 64 })` for a smaller simulation interval, more passes through contact constraints and a larger allowance for fast motion.

The solver checks dynamic bodies against enabled neighbors. It uses axis-aligned bounds to reject distant pairs, face projections for yawed boxes and nearest points for sphere contacts. For large groups of moving bodies, a sweep along the widest axis prunes distant pairs while preserving the solver’s contact order. Each fixed step subdivides motion according to speed and the smallest moving half extent, up to `maxSubsteps` (default 32). Choose a timestep and cap that keep individual travel below half the smallest moving radius or half extent. This is a discrete collision solver.

Sequential impulses resolve normal velocity and sliding friction. The solver carries support impulses across frames, estimates remaining flight time after a rebound, and corrects overlap separately from velocity. Increase `iterations` from the default of 16 for taller stacks or large mass differences.

## Compare two collisions

Keep the initial positions and time step fixed in the crates demo. Change the contact friction and compare the bottom crate’s displacement at two seconds with the original `0.40` metres. Use the [reference checks](#reference-checks) to compare the motion with Rapier.

## Reference checks

Run `npm test` to build the library and run the local checks. [Install from source](#install-from-source) to use it in another project.

Run `npm run test:reference` to compare seven scenarios against [Rapier](https://rapier.rs/) with rotations locked. The [comparison guide](reference/README.md) gives the measurements and tolerances. The official WebAssembly module runs only in the development check. `npm run test:package` installs the packed library in an isolated project and verifies both Node.js and a browser bundle.

[Apache-2.0](LICENSE)

## Install from source

Run these commands from the repository root to test the package in a temporary project. The final command prints `PhysicsWorld`, confirming that the installed package exports it.

```sh
npm install
app=$(mktemp -d)
npm pack --silent --pack-destination "$app"
npm --prefix "$app" install "$app"/*.tgz
(cd "$app" && node --input-type=module -e "import { PhysicsWorld } from 'rapier-typescript'; console.log(PhysicsWorld.name)")
```
