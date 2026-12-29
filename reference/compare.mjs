import assert from "node:assert/strict"
import RAPIER from "@dimforge/rapier3d-compat"
import { PhysicsWorld } from "rapier-typescript"

await RAPIER.init()

const sphere = { type: "sphere", radius: 0.5 }
const box = (...halfExtents) => ({ type: "box", halfExtents })
const cube = box(0.5, 0.5, 0.5)
const floor = { type: "fixed", shape: box(10, 10, 0.5), position: [0, 0, -0.5], friction: 0.2 }
const zero = [0, 0, 0]
const down = [0, 0, -9.81]

// Tolerances are absolute differences per axis, in meters and meters per second.
// Sample both sides of an impact, leaving room for a one-step change in its timing.
const cases = [
  {
    name: "Free fall",
    hz: 240,
    gravity: down,
    frames: [60, 120, 240],
    position: 0.02,
    velocity: 0.0002,
    bodies: [{ shape: sphere, position: [1, 2, 5], velocity: [1.25, -0.6, 0.5] }],
  },
  {
    name: "First bounce",
    hz: 240,
    gravity: down,
    frames: [120, 180, 240, 260, 320],
    position: 0.05,
    velocity: 0.08,
    bodies: [
      { ...floor, restitution: 0.5 },
      { shape: sphere, position: [0, 0, 2.5], restitution: 0.9 },
    ],
  },
  {
    name: "Unequal mass impact",
    hz: 240,
    gravity: zero,
    frames: [1, 60, 120, 180],
    position: 0.02,
    velocity: 0.0002,
    bodies: [
      { shape: sphere, position: [-2.5, 0, 0], mass: 1, impulse: [4, 0, 0], restitution: 0.9 },
      { shape: sphere, position: zero, mass: 3, restitution: 0.5 },
    ],
  },
  {
    name: "Oblique wall",
    hz: 240,
    gravity: zero,
    frames: [60, 150, 240],
    position: 0.025,
    velocity: 0.0002,
    bodies: [
      { type: "fixed", position: zero, shape: box(0.15, 5, 1), yaw: Math.PI / 4, restitution: 0.5 },
      { shape: sphere, position: [-2, -2, 0], velocity: [4, 2, 0.5], restitution: 0.9 },
    ],
  },
  {
    name: "Diagonal slide",
    hz: 240,
    gravity: down,
    frames: [60, 120, 240, 480],
    position: 0.015,
    velocity: 0.002,
    bodies: [floor, { shape: cube, position: [0, 0, 0.5], velocity: [3, 4, 0], friction: 0.6 }],
  },
  {
    name: "Three-box stack",
    hz: 60,
    gravity: down,
    frames: [30, 60, 120, 300],
    position: 0.003,
    velocity: 0.003,
    bodies: [floor, ...[0.5, 1.5, 2.5].map((z) => ({ shape: cube, position: [0, 0, z], friction: 0.6 }))],
  },
  {
    name: "Kinematic push",
    hz: 60,
    gravity: zero,
    frames: [15, 45, 60, 90],
    position: 0.002,
    velocity: 0.0002,
    bodies: [
      { type: "kinematic", shape: cube, position: [-2, 0, 0], velocity: [2, 0, 0] },
      { shape: cube, position: zero },
    ],
  },
]

function vector([x, y, z]) {
  return { x, y, z }
}

function referenceBody(world, options) {
  const { type, shape, position, velocity, mass, yaw, friction, restitution } = options
  const rigid =
    type === "fixed"
      ? RAPIER.RigidBodyDesc.fixed()
      : type === "kinematic"
        ? RAPIER.RigidBodyDesc.kinematicVelocityBased()
        : RAPIER.RigidBodyDesc.dynamic()
  const body = world.createRigidBody(
    rigid
      .setTranslation(...position)
      .setLinvel(...velocity)
      .setRotation({ x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) })
      .lockRotations()
      .setCanSleep(false),
  )
  const collider =
    shape.type === "sphere"
      ? RAPIER.ColliderDesc.ball(shape.radius)
      : RAPIER.ColliderDesc.cuboid(...shape.halfExtents)
  world.createCollider(
    collider
      .setMass(mass)
      .setFriction(friction)
      .setRestitution(restitution)
      .setFrictionCombineRule(RAPIER.CoefficientCombineRule.Average)
      .setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Average),
    body,
  )
  return body
}

function compare(scene) {
  const timestep = 1 / scene.hz
  const native = new PhysicsWorld({ gravity: [...scene.gravity], timestep })
  const reference = new RAPIER.World(vector(scene.gravity))
  reference.timestep = timestep
  const max = { position: 0, velocity: 0 }
  let checked = 0

  function check(frame, index, key, actual, expected) {
    assert.equal(actual.length, 3)
    for (const [i, axis] of ["x", "y", "z"].entries()) {
      const path = `${scene.name}, frame ${frame}, body ${index}, ${key}.${axis}`
      const delta = Math.abs(actual[i] - expected[axis])
      assert.ok(Number.isFinite(actual[i]) && Number.isFinite(expected[axis]), path + " must be finite")
      assert.ok(delta <= scene[key], `${path}: ${actual[i]} vs ${expected[axis]}, tolerance ${scene[key]}`)
      max[key] = Math.max(max[key], delta)
      checked++
    }
  }

  try {
    const pairs = scene.bodies.map(({ impulse, ...settings }) => {
      const options = {
        type: "dynamic",
        velocity: zero,
        yaw: 0,
        mass: 1,
        friction: 0,
        restitution: 0,
        ...settings,
      }
      const body = native.createBody(structuredClone(options))
      const ref = referenceBody(reference, options)
      if (impulse) {
        body.applyImpulse([...impulse])
        ref.applyImpulse(vector(impulse), true)
      }
      return { body, ref }
    })
    for (let frame = 1; frame <= scene.frames.at(-1); frame++) {
      native.step()
      reference.step()
      if (!scene.frames.includes(frame)) continue
      pairs.forEach(({ body, ref }, i) => {
        if (scene.bodies[i].type === "fixed") return
        check(frame, i, "position", body.position, ref.translation())
        check(frame, i, "velocity", body.velocity, ref.linvel())
      })
    }
    assert.ok(checked > 0)
    return {
      scenario: scene.name,
      checked,
      "max m": max.position.toExponential(3),
      "max m/s": max.velocity.toExponential(3),
    }
  } finally {
    reference.free()
  }
}

console.log("Rapier", RAPIER.version())
const results = cases.map(compare)
console.table(results)
console.log(
  `Compared ${results.reduce((n, r) => n + r.checked, 0)} coordinates across ${results.length} scenarios.`,
)
