// Run `npm run demo` from the repository root.

import { PhysicsWorld } from "rapier-typescript"

const world = new PhysicsWorld({ timestep: 1 / 120 })
world.createBody({
  type: "fixed",
  shape: { type: "box", halfExtents: [12, 4, 0.5] },
  position: [0, 0, -0.5],
})
const crates = [0.5, 1.5, 2.5].map((z) =>
  world.createBody({
    shape: { type: "box", halfExtents: [0.5, 0.5, 0.5] },
    position: [0, 0, z],
    mass: 2,
  }),
)
const ball = world.createBody({
  shape: { type: "sphere", radius: 0.35 },
  position: [-3, 0, 0.35],
  mass: 2,
  friction: 0.1,
  restitution: 0.6,
})
ball.applyImpulse([14, 0, 0])
const show = (body) => body.position.map((n) => n.toFixed(2)).join(", ")
console.log("Seconds    Ball (m)            Crates, bottom to top (m)")
for (let i = 0; i <= 8; i++) {
  if (i) world.step(30)
  console.log(world.time.toFixed(2).padEnd(11) + show(ball).padEnd(20) + crates.map(show).join(" | "))
}
