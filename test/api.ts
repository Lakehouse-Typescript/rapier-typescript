import {
  PhysicsWorld,
  RigidBody,
  type BodyOptions,
  type BodyType,
  type Vec3,
  type Contact,
  type RayHit,
  type RayOptions,
  type PhysicsWorldOptions,
  type Shape,
} from "rapier-typescript"

const options: PhysicsWorldOptions = {
  gravity: [0, 0, -9.8],
  timestep: 1 / 60,
  maxSubsteps: 5,
  iterations: 12,
}
const world = new PhysicsWorld(options)
const shape: Shape = { type: "box", halfExtents: [1, 2, 3] } as const
const type: BodyType = "kinematic"
const desc: BodyOptions = { shape, type, position: [0, 0, 4], enabled: false }
const box: RigidBody = world.createBody(desc)
const ball = world.createBody({ shape: { type: "sphere", radius: 0.5 }, mass: 2, restitution: 1 })
const radius: number = ball.applyImpulse([0, 0, 0]).shape.radius
const block = new RigidBody({ shape })
const extents: Readonly<Vec3> = block.shape.halfExtents
const marked = { type: "sphere", radius, tag: "player" } as const
const copied = world.createBody({ shape: marked })
// @ts-expect-error Only the normalized shape is copied.
void copied.shape.tag
// @ts-expect-error Sphere shapes only have a radius.
void ball.shape.halfExtents
void extents
const point: Vec3 = box.position
box.velocity = [0, 0, 1]
box.enabled = true
box.yaw += 0.4
ball.position = point
ball.applyImpulse([1, 2, 3])
const contacts: readonly Contact[] = world.step(2).contacts
const filter: RayOptions = { exclude: ball }
const hit: RayHit | null = world.castRay(point, [1, 0, 0] as const, 10, filter)
if (hit) hit.body.applyImpulse(hit.normal)
for (const { a, b, normal, impulse } of contacts) if (a === ball && b === box) point[0] += normal[0] * impulse
world.removeBody(box)
// @ts-expect-error Box shapes take half extents.
world.createBody({ shape: { type: "box", radius: 3 } })
// @ts-expect-error Solver positions have three components.
ball.position = [0, 0]
// @ts-expect-error Shape dimensions are immutable.
if (box.shape.type === "box") box.shape.halfExtents[0] = 4
