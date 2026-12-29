import test from "node:test"
import assert from "node:assert/strict"
import { PhysicsWorld } from "rapier-typescript"

function vector(actual, expected) {
  for (let i = 0; i < 3; i++) assert.ok(Math.abs(actual[i] - expected[i]) < 1e-9, actual + " vs " + expected)
}
const cube = { type: "box", halfExtents: [1, 1, 1] }
const ball = { type: "sphere", radius: 1 }

test("range finding measures the nearest surface in meters and can skip the sensor body", () => {
  const world = new PhysicsWorld()
  const car = world.createBody({ type: "kinematic", shape: cube })
  const wall = world.createBody({ type: "fixed", shape: cube, position: [-15, 0, 0] })
  const target = world.createBody({ shape: ball, position: [-8, 0, 0] })
  const ray = (limit, dir = -1) => world.castRay(car.position, [dir, 0, 0], limit, { exclude: car })
  assert.equal(ray(6.999), null)
  assert.equal(ray(100, 1), null)
  for (const d of [-1, -10000, -1e-220, -1e230]) {
    const hit = ray(7, d)
    assert.equal(hit.body, target)
    assert.equal(hit.distance, 7)
    vector(hit.normal, [1, 0, 0])
    vector(hit.point, [-7, 0, 0])
  }
  target.enabled = false
  assert.equal(ray(16).body, wall)
  world.removeBody(wall)
  assert.equal(ray(20), null)
  target.enabled = true
  target.position[0] = -4
  assert.equal(ray(4).distance, 3)
  assert.equal(world.time, 0)
  assert.equal(world.contacts.length, 0)
})

test("a rotated box uses its actual faces, including vertical and parallel rays", () => {
  const world = new PhysicsWorld()
  const body = world.createBody({
    shape: { type: "box", halfExtents: [1, 3, 2] },
    yaw: Math.PI / 4,
    position: [5, 5, 1],
  })
  const c = Math.SQRT1_2
  const ray = world.castRay([0, 0, 1], [4, 4, 0], 20)
  assert.equal(ray.body, body)
  vector(ray.point, [5 - c, 5 - c, 1])
  vector(ray.normal, [-c, -c, 0])
  assert.ok(Math.abs(ray.distance - (Math.sqrt(50) - 1)) < 1e-9)
  const roof = world.castRay([5, 5, 7], [0, 0, -3], 4)
  assert.equal(roof.distance, 4)
  vector(roof.normal, [0, 0, 1])
  assert.equal(world.castRay([7, 7, 7], [0, 0, -1], 20), null)
  body.yaw = Math.PI / 2
  const side = world.castRay([0, 5, 1], [1, 0, 0], 6)
  vector(side.point, [2, 5, 1])
  vector(side.normal, [-1, 0, 0])
  assert.equal(world.castRay([0, 6.1, 1], [1, 0, 0], 20), null)
})

test("grazing and diagonal sphere rays return the surface position and unit normal", () => {
  const w = new PhysicsWorld()
  const a = w.createBody({ shape: ball, position: [5, 1, 0] })
  const tangent = w.castRay([0, 0, 0], [7, 0, 0], 8)
  assert.equal(tangent.distance, 5)
  vector(tangent.point, [5, 0, 0])
  vector(tangent.normal, [0, -1, 0])
  assert.equal(w.castRay([0, -0.000001, 0], [1, 0, 0], 99), null)
  a.position = [3, 4, 0]
  const hit = w.castRay([0, 0, 0], [3, 4, 0], 4)
  vector(hit.normal, [-0.6, -0.8, 0])
  vector(hit.point, [2.4, 3.2, 0])
  assert.ok(Math.abs(hit.distance - 4) < 1e-9)
})

test("inside and surface starts return an immediate hit with stable creation-order ties", () => {
  for (const shape of [ball, cube]) {
    const w = new PhysicsWorld()
    const first = w.createBody({ shape })
    const second = w.createBody({ shape })
    for (const x of [0, 0.5, 1]) {
      const p = [x, 0, 0]
      const hit = w.castRay(p, [1, 0, 0], 0)
      assert.equal(hit.body, first)
      assert.equal(hit.distance, 0)
      assert.notEqual(hit.point, p)
      vector(hit.point, p)
      vector(hit.normal, [0, 0, 0])
    }
    assert.equal(w.castRay([-5, 0, 0], [1, 0, 0], 10).body, first)
    assert.equal(w.castRay([-5, 0, 0], [1, 0, 0], 10, { exclude: first }).body, second)
  }
})

test("invalid directions and distances are rejected even in an empty world", () => {
  const w = new PhysicsWorld()
  assert.throws(() => w.castRay([NaN, 0, 0], [1, 0, 0], 1), /origin/)
  assert.throws(() => w.castRay([0, 0, 0], [0, 0, 0], 1), /nonzero/)
  assert.throws(() => w.castRay([0, 0, 0], [1, 0], 1), /direction/)
  for (const limit of [-1, Infinity, NaN])
    assert.throws(() => w.castRay([0, 0, 0], [1, 0, 0], limit), /maxDistance/)
})
