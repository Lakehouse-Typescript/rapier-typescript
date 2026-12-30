import { test } from "node:test"
import assert from "node:assert/strict"
import { PhysicsWorld, RigidBody } from "rapier-typescript"

const box = (...halfExtents) => ({ type: "box", halfExtents })
const sphere = (radius) => ({ type: "sphere", radius })
const cube = box(0.5, 0.5, 0.5)
const still = () => new PhysicsWorld({ gravity: [0, 0, 0] })
const floor = (w, opts = {}) =>
  w.createBody({ shape: box(20, 20, 0.5), position: [0, 0, -0.5], type: "fixed", ...opts })
function near(actual, expected, tol = 1e-9) {
  assert.ok(
    Number.isFinite(actual) && Math.abs(actual - expected) <= tol,
    actual + " expected " + expected + " ± " + tol,
  )
}
function vector(a, b, tol) {
  for (let i = 0; i < 3; i++) near(a[i], b[i], tol)
}

test("coordinates use SI units and impulses change momentum before stepping", () => {
  const world = new PhysicsWorld({ gravity: [0, 2, -10] })
  const ball = world.createBody({ shape: sphere(0.25), position: [0, 0, 10], mass: 2 })
  assert.ok(ball instanceof RigidBody)
  assert.equal(ball.applyImpulse([6, 0, 4]), ball)
  vector(ball.velocity, [3, 0, 2])
  assert.equal(world.step(60), world)
  near(world.time, 1)
  vector(ball.position, [3, 1, 7])
  vector(ball.velocity, [3, 2, -8])
  world.step(0)
  near(world.time, 1)
})

test("a falling sphere hits, rebounds and settles on a box", () => {
  const w = new PhysicsWorld({ timestep: 1 / 240 })
  const ground = floor(w, { restitution: 0.5 })
  const ball = w.createBody({ shape: sphere(0.5), position: [0, 0, 2.5], restitution: 0.9, mass: 2 })
  w.step(150)
  assert.equal(w.contacts.length, 0)
  for (let i = 0; i < 6 && !w.contacts.length; i++) w.step()
  const hit = w.contacts[0]
  assert.equal(hit.a, ground)
  assert.equal(hit.b, ball)
  assert.ok(hit.penetration > 0)
  vector(hit.normal, [0, 0, 1])
  const impactTime = Math.sqrt(4 / 9.81)
  const remaining = w.time - impactTime
  const exit = 0.7 * 9.81 * impactTime
  near(hit.impulse, 2 * 1.7 * 9.81 * impactTime)
  near(ball.velocity[2], exit - 9.81 * remaining)
  near(ball.position[2], 0.5 + exit * remaining - 4.905 * remaining ** 2)
  w.step(4000)
  near(ball.position[2], 0.5)
  near(ball.velocity[2], 0)
  near(w.contacts[0].impulse, (2 * 9.81) / 240)
})

test("unequal-mass head-on impact conserves linear momentum and kinetic energy", () => {
  const w = still()
  const a = w.createBody({
    shape: sphere(0.4),
    position: [-2, 0, 0],
    mass: 1,
    restitution: 1,
    velocity: [4, 0, 0],
  })
  const b = w.createBody({ shape: sphere(0.6), mass: 3, restitution: 1 })
  w.step(15)
  near(w.contacts[0].impulse, 6)
  near(a.velocity[0], -2)
  near(b.velocity[0], 2)
  near(a.velocity[0] + 3 * b.velocity[0], 4)
  near(a.velocity[0] ** 2 + 3 * b.velocity[0] ** 2, 16)
  w.step(15)
  near(a.position[0], -1.5)
  near(b.position[0], 0.5)
  assert.equal(w.contacts.length, 0)
})

test("adaptive subdivision catches a fast ball crossing a thin wall", () => {
  const w = still()
  const ball = w.createBody({
    shape: sphere(0.1),
    position: [-1, 0, 0],
    velocity: [100, 0, 0],
    restitution: 1,
  })
  w.createBody({ shape: box(0.01, 1, 1), type: "fixed", restitution: 1 })
  w.step()
  near(ball.velocity[0], -100)
  near(ball.position[0], -0.11 - (100 / 60 - 0.89))
  assert.equal(w.contacts.length, 1)
  near(w.contacts[0].impulse, 200)
})

test("the sphere uses a box's actual corner, edge and closest interior face", () => {
  for (const reversed of [false, true]) {
    const w = still()
    const makeBox = () => w.createBody({ shape: cube, type: "fixed" })
    if (!reversed) makeBox()
    const ball = w.createBody({ shape: sphere(0.5), position: [0.8, 0.8, 0.8] })
    if (reversed) makeBox()
    w.step()
    assert.equal(w.contacts.length, 0)
    ball.position = [0.7, 0.7, 0.7]
    w.step()
    const d = 0.5 + 0.5 / Math.sqrt(3)
    vector(ball.position, [d, d, d])
    vector(w.contacts[0].normal, Array(3).fill((reversed ? -1 : 1) / Math.sqrt(3)))
    ball.position = [0.7, 0.7, 0]
    w.step()
    near(ball.position[0], 0.5 + 0.5 / Math.sqrt(2))
    ball.position = [0, -0.3, 0.1]
    w.step()
    vector(ball.position, [0, -1, 0.1])
    vector(ball.velocity, [0, 0, 0])
  }
})

test("yawed wall deflects spheres and cuboids on its face, preserving tangential velocity", () => {
  const c = Math.SQRT1_2
  for (const shape of [cube, sphere(0.5)])
    for (const reverse of [false, true]) {
      const w = still()
      const wall = () =>
        w.createBody({ type: "fixed", shape: box(0.15, 6, 1), yaw: Math.PI / 4, friction: 0, restitution: 1 })
      if (!reverse) wall()
      const mover = w.createBody({
        shape,
        position: [-2, -2, 0],
        velocity: [4, 2, 0.2],
        friction: 0,
        restitution: 1,
      })
      if (reverse) wall()
      for (let i = 0; i < 60 && !w.contacts.length; i++) w.step()
      const sign = reverse ? 1 : -1
      vector(w.contacts[0].normal, [c * sign, c * sign, 0])
      vector(mover.velocity, [-2, -4, 0.2])
      assert.ok((mover.position[0] + mover.position[1]) * c <= -(0.15 + (shape === cube ? c : 0.5)) + 1e-9)
    }
})

test("rotated boxes can overlap broad bounds while their actual faces remain separated", () => {
  const w = still()
  const narrow = box(0.05, 2, 0.5)
  w.createBody({ type: "fixed", shape: narrow, yaw: Math.PI / 4 })
  const other = w.createBody({ shape: narrow, yaw: Math.PI / 4, position: [0.1, 0.1, 0] })
  w.step()
  assert.equal(w.contacts.length, 0)
  other.position = [0.03, 0.03, 0]
  w.step()
  near(Math.hypot(...other.position), 0.1)
  vector(other.velocity, [0, 0, 0])
})

test("diagonal Coulomb friction slows uniformly and stops without reversing", () => {
  const w = new PhysicsWorld({ gravity: [0, 0, -10] })
  floor(w, { friction: 0.2 })
  const body = w.createBody({ shape: cube, position: [0, 0, 0.5], velocity: [3, 4, 0], friction: 0.6 })
  w.step(30)
  vector(body.velocity, [1.8, 2.4, 0])
  w.step(60)
  vector(body.velocity, [0, 0, 0])
  near(body.position[0], 1.875, 0.03)
  near(body.position[1], 2.5, 0.04)
  const resting = [...body.position]
  w.step(60)
  vector(body.position, resting)
})

test("support impulses keep stacked crates stationary in either insertion order", () => {
  for (const reverse of [false, true]) {
    const w = new PhysicsWorld()
    const ground = floor(w)
    const crates = []
    for (let i = 0; i < 6; i++) {
      const z = reverse ? 5 - i : i
      crates[z] = w.createBody({ shape: cube, position: [0, 0, z + 0.5] })
    }
    w.step(600)
    assert.equal(w.contacts.length, 6)
    near(w.contacts.find((c) => c.a === ground).impulse, (6 * 9.81) / 60)
    for (const [i, item] of crates.entries()) {
      near(item.position[2], 0.5 + i, 0.002)
      vector(item.velocity, [0, 0, 0], 1e-8)
    }
    const top = crates.at(-1)
    top.applyImpulse([0, 0, 6])
    w.step()
    near(top.velocity[2], 6 - 9.81 / 60)
    assert.ok(!w.contacts.some((c) => c.b === top || c.a === top))
  }
})

test("velocity-driven bodies push crates and carry riders while retaining their speed", () => {
  const w = still()
  const pusher = w.createBody({ type: "kinematic", shape: cube, position: [-2, 0, 0], velocity: [2, 0, 0] })
  const crate = w.createBody({ shape: cube })
  pusher.applyImpulse([0, 1, 9])
  w.step(60)
  vector(pusher.velocity, [2, 0, 0])
  vector(crate.velocity, [2, 0, 0])
  vector(crate.position, [1, 0, 0])
  const lift = new PhysicsWorld()
  const platform = lift.createBody({
    type: "kinematic",
    shape: box(4, 4, 0.5),
    position: [0, 0, -0.5],
    velocity: [0.4, 0, 1],
  })
  const rider = lift.createBody({ shape: cube, position: [0, 0, 0.5] })
  lift.step(60)
  vector(platform.velocity, [0.4, 0, 1])
  vector(rider.velocity, [0.4, 0, 1])
  near(rider.position[2], 1.5)
  near(rider.position[0], 0.4, 0.03)
})

test("disabling a collider opens a path and removing a body clears stale contacts", () => {
  const w = still()
  const gate = w.createBody({ shape: cube, type: "fixed", velocity: [1, 0, 0] })
  gate.applyImpulse([1, 0, 0])
  const player = w.createBody({ shape: sphere(0.5), position: [-1, 0, 0], velocity: [1, 0, 0] })
  w.step()
  vector(gate.position, [0, 0, 0])
  vector(player.velocity, [0, 0, 0])
  gate.enabled = false
  player.applyImpulse([2, 0, 0])
  w.step(60)
  near(player.position[0], 1)
  assert.equal(w.contacts.length, 0)
  gate.enabled = true
  player.velocity[0] = -1
  w.step()
  assert.equal(w.contacts.length, 1)
  assert.ok(w.removeBody(gate))
  assert.equal(w.removeBody(gate), false)
  assert.equal(w.contacts.length, 0)
  assert.deepEqual(w.bodies, [player])
  player.enabled = false
  const before = [...player.position]
  w.step(100)
  vector(player.position, before)
})

test("state copies, validation and deterministic stepping", () => {
  const world = new PhysicsWorld()
  const p = [0, 0, 1],
    s = box(1, 2, 3)
  const item = world.createBody({ shape: s, position: p })
  p[0] = 99
  s.halfExtents[1] = 55
  vector(item.position, [0, 0, 1])
  vector(item.shape.halfExtents, [1, 2, 3])
  for (const props of [
    { type: "unknown" },
    { mass: 0 },
    { enabled: 2 },
    { friction: -1 },
    { yaw: Infinity },
    { restitution: 1.2 },
    { velocity: [0, 2] },
    { position: [0, 0, NaN] },
    { shape: box(1, -1, 1) },
    { shape: sphere(0) },
    { shape: { type: "octagon" } },
  ]) {
    assert.throws(() => world.createBody({ shape: cube, ...props }))
  }
  assert.equal(world.bodies.length, 1)
  for (const options of [{ timestep: 0 }, { iterations: 1.2 }, { maxSubsteps: 0 }, { gravity: [1, NaN, 3] }])
    assert.throws(() => new PhysicsWorld(options))
  assert.throws(() => world.step(-1))
  assert.throws(() => item.applyImpulse([NaN, 1, 1]))
  item.velocity[0] = NaN
  assert.throws(() => world.step(), /velocity/)
  function trial(batch) {
    const w = new PhysicsWorld()
    floor(w)
    const b = w.createBody({ shape: sphere(0.2), position: [0, 0, 2], velocity: [1, 2, 3], restitution: 0.8 })
    if (batch) w.step(120)
    else for (let i = 0; i < 120; i++) w.step()
    return [b.position, b.velocity, w.time]
  }
  assert.deepEqual(trial(true), trial(false))
})

test("elastic rebounds preserve potential plus kinetic energy over repeated impacts", () => {
  const w = new PhysicsWorld()
  floor(w, { restitution: 1 })
  const ball = w.createBody({ shape: sphere(0.5), position: [0, 0, 2.5], restitution: 1 })
  for (let i = 0; i < 1800; i++) {
    w.step()
    near(ball.position[2] + ball.velocity[2] ** 2 / (2 * 9.81), 2.5, 1e-9)
  }
})

test("large scenes keep the same ordered contacts and impulses as isolated groups", () => {
  function setup(padded, axis) {
    const world = new PhysicsWorld({ timestep: 1 / 60, iterations: 8 })
    world.createBody({ shape: cube, position: [0, 0, 1.5] })
    floor(world)
    world.createBody({ shape: cube, position: [0, 0, 0.5] })
    world.createBody({
      type: "kinematic",
      shape: box(0.1, 1, 2),
      position: [-2, 0, 1],
      velocity: [1.5, 0, 0],
    })
    world.createBody({ shape: sphere(0.3), position: [1, 0, 0.3], velocity: [-1, 0, 0] })
    world.createBody({ shape: cube, position: [4, 0, 0.5], yaw: Math.PI / 3 })
    // Retain one falling body in both runs to match speed-adaptive stepping.
    for (let i = 0; i < (padded ? 100 : 1); i++) {
      const position = [30, 30, 30]
      position[axis] += 3 * i
      world.createBody({ shape: cube, position })
    }
    return world
  }
  for (const axis of [0, 1, 2]) {
    const local = setup(false, axis),
      full = setup(true, axis)
    for (let i = 0; i < 40; i++) {
      for (const world of [local, full]) {
        if (i === 10) world.bodies[3].enabled = false
        if (i === 15) {
          world.bodies[3].enabled = true
          world.bodies[5].position = [1.35, 0, 0.5]
          world.bodies[5].yaw = 0.31
        }
        if (i === 20) world.bodies[4].velocity = [30, 0, 0]
        world.step(2)
      }
      assert.deepEqual(full.bodies.slice(0, local.bodies.length), local.bodies)
      assert.deepEqual(full.contacts, local.contacts)
    }
  }
})

test("the broad phase retains near-touching pairs and leaves exact separation to the contact solver", () => {
  const world = still()
  for (let i = 0; i < 100; i++) {
    world.createBody({ shape: cube, position: [i * 4, 0, 0] })
    world.createBody({ shape: cube, position: [i * 4 + 1 + (i % 2 ? 1.1e-9 : 0.9e-9), 0, 0] })
  }
  world.step()
  assert.equal(world.contacts.length, 50)
  for (const [i, contact] of world.contacts.entries()) {
    assert.equal(contact.a, world.bodies[4 * i])
    assert.equal(contact.b, world.bodies[4 * i + 1])
  }
})
