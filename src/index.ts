import {
  RigidBody,
  checkVector,
  positive,
  validateState,
  type BodyOptions,
  type Shape,
  type Vec3,
} from "./body.js"
import { Frame, Sweep, collide } from "./collision.js"
import { rayQuery, type RayHit, type RayOptions } from "./ray.js"
export { RigidBody, type BodyOptions, type BodyType, type Shape, type Vec3 } from "./body.js"
export type { RayHit, RayOptions }

export interface PhysicsWorldOptions {
  gravity?: Readonly<Vec3>
  /** Seconds per step. Defaults to 1/60. */
  timestep?: number
  /** Sequential impulse passes per internal substep. Defaults to 16. */
  iterations?: number
  /** Maximum speed-adaptive subdivisions per step. Defaults to 32. */
  maxSubsteps?: number
}

export interface Contact {
  readonly a: RigidBody
  readonly b: RigidBody
  /** Unit vector from a toward b. */
  readonly normal: Vec3
  /** Maximum overlap in meters before position correction. */
  readonly penetration: number
  /** Total normal impulse in newton seconds over the last step. */
  readonly impulse: number
}

const zero: Vec3 = [0, 0, 0]
function speed(body: RigidBody) {
  return body.type === "fixed" ? zero : body.velocity
}
function along(a: Vec3, b: Vec3, n: Vec3) {
  return (b[0] - a[0]) * n[0] + (b[1] - a[1]) * n[1] + (b[2] - a[2]) * n[2]
}
function distribute(a: Vec3, b: Vec3, ma: number, mb: number, x: number, y: number, z: number) {
  if (ma) {
    a[0] -= x * ma
    a[1] -= y * ma
    a[2] -= z * ma
  }
  if (mb) {
    b[0] += x * mb
    b[1] += y * mb
    b[2] += z * mb
  }
}

class Constraint {
  readonly total: number
  readonly target: number
  readonly separation: number
  readonly friction: number
  readonly tangent: Vec3 = [0, 0, 0]
  impulse = 0

  constructor(
    readonly a: RigidBody,
    readonly b: RigidBody,
    readonly normal: Vec3,
    readonly penetration: number,
    readonly key: number,
    readonly order: number,
    gravity: Vec3,
    readonly dt: number,
  ) {
    this.total = a.inverseMass + b.inverseMass
    const incoming = -along(speed(a), speed(b), normal)
    this.friction = (a.friction + b.friction) * 0.5
    // Rewind the normal motion to impact, then integrate the remaining
    // flight time. Reflecting the end velocity would add energy each bounce.
    const acc = along(a.inverseMass ? gravity : zero, b.inverseMass ? gravity : zero, normal)
    const speedAtHit = Math.sqrt(Math.max(0, incoming * incoming + 2 * acc * penetration))
    const remaining = incoming > 0 ? Math.min(dt, (2 * penetration) / (incoming + speedAtHit)) : 0
    const approach = incoming + acc * remaining
    const threshold = Math.max(0.02, 1.5 * Math.abs(acc) * dt)
    const rebound = approach > threshold ? approach * (a.restitution + b.restitution) * 0.5 : 0
    this.target = rebound > 0 ? Math.max(0, rebound + acc * remaining) : 0
    const flight = this.target > 0 ? (rebound + this.target) * remaining * 0.5 : 0
    this.separation = along(a.position, b.position, normal) + penetration + flight
  }

  // Reuse only sustained support, never a past bounce. Starting with the
  // previous force estimate keeps gravity from accumulating in tall stacks.
  warmStart(prior: Constraint | undefined) {
    if (
      !prior ||
      prior.a !== this.a ||
      prior.b !== this.b ||
      this.target ||
      prior.target ||
      along(zero, prior.normal, this.normal) < 0.999
    )
      return
    this.impulse = (prior.impulse * this.dt) / prior.dt
    const { a, b, normal: n, impulse: j } = this
    distribute(speed(a), speed(b), a.inverseMass, b.inverseMass, n[0] * j, n[1] * j, n[2] * j)
  }

  solve() {
    const { a, b, normal: n, total, tangent: t } = this
    const va = speed(a),
      vb = speed(b),
      ma = a.inverseMass,
      mb = b.inverseMass
    // Project positions separately so resolving overlap adds no kinetic energy.
    const correction = (this.separation - along(a.position, b.position, n)) / total
    if (correction > 0)
      distribute(a.position, b.position, ma, mb, n[0] * correction, n[1] * correction, n[2] * correction)
    const previous = this.impulse
    this.impulse = Math.max(0, previous + (this.target - along(va, vb, n)) / total)
    const delta = this.impulse - previous
    if (delta) distribute(va, vb, ma, mb, n[0] * delta, n[1] * delta, n[2] * delta)
    if (this.friction === 0) return
    const vn = along(va, vb, n)
    let x = t[0] - (vb[0] - va[0] - vn * n[0]) / total
    let y = t[1] - (vb[1] - va[1] - vn * n[1]) / total
    let z = t[2] - (vb[2] - va[2] - vn * n[2]) / total
    // One Coulomb bound on the entire tangent plane avoids diagonal bias.
    const limit = this.friction * this.impulse,
      length = Math.hypot(x, y, z)
    if (length > limit) {
      const ratio = limit / length
      x *= ratio
      y *= ratio
      z *= ratio
    }
    distribute(va, vb, ma, mb, x - t[0], y - t[1], z - t[2])
    t[0] = x
    t[1] = y
    t[2] = z
  }
}

function count(value: number, name: string, min = 1) {
  if (!Number.isSafeInteger(value) || value < min)
    throw new RangeError(name + " must be an integer >= " + min)
  return value
}

export class PhysicsWorld {
  readonly timestep: number
  readonly gravity: Vec3
  readonly iterations: number
  readonly maxSubsteps: number
  private readonly members: RigidBody[] = []
  private latest: Contact[] = []
  private steps = 0
  private readonly supports = new Map<number, Constraint>()

  constructor(options: PhysicsWorldOptions = {}) {
    this.timestep = positive(options.timestep ?? 1 / 60, "timestep")
    this.iterations = count(options.iterations ?? 16, "iterations")
    this.maxSubsteps = count(options.maxSubsteps ?? 32, "maxSubsteps")
    const g = options.gravity ?? [0, 0, -9.81]
    checkVector(g, "gravity")
    this.gravity = [...g]
  }
  get time(): number {
    return this.steps * this.timestep
  }
  get bodies(): readonly RigidBody[] {
    return this.members
  }
  get contacts(): readonly Contact[] {
    return this.latest
  }

  createBody<S extends Shape>(options: BodyOptions<S>): RigidBody<S> {
    const body = new RigidBody(options)
    this.members.push(body)
    return body
  }
  removeBody(body: RigidBody): boolean {
    const index = this.members.indexOf(body)
    if (index < 0) return false
    this.members.splice(index, 1)
    this.supports.clear()
    this.latest = this.latest.filter((c) => c.a !== body && c.b !== body)
    return true
  }

  /** Return the nearest enabled body along a ray, using the current poses and a range in meters. */
  castRay(
    origin: Readonly<Vec3>,
    direction: Readonly<Vec3>,
    maxDistance: number,
    options: RayOptions = {},
  ): RayHit | null {
    return rayQuery(this.members, origin, direction, maxDistance, options)
  }

  /** Advance whole fixed steps. The final contact list includes transient impacts. */
  step(steps = 1): this {
    count(steps, "steps", 0)
    if (steps === 0) return this
    checkVector(this.gravity, "gravity")
    const frames: Frame[] = [],
      dynamic: number[] = []
    let extent = Infinity
    for (const body of this.members) {
      validateState(body)
      if (!body.enabled) continue
      const frame = new Frame(body)
      if (body.type === "dynamic") dynamic.push(frames.length)
      if (body.type !== "fixed") extent = Math.min(extent, frame.extent)
      frames.push(frame)
    }
    const sweep =
      frames.length >= 96 && dynamic.length >= Math.max(16, frames.length / 16)
        ? new Sweep(frames)
        : undefined
    const g = Math.hypot(...this.gravity)
    for (let i = 0; i < steps; i++) {
      let maxSpeed = 0
      for (const { body } of frames)
        if (body.type !== "fixed") maxSpeed = Math.max(maxSpeed, Math.hypot(...body.velocity))
      const travel = (maxSpeed + g * this.timestep) * this.timestep
      const divisions = Math.min(this.maxSubsteps, Math.max(1, Math.ceil((2 * travel) / extent)))
      const dt = this.timestep / divisions
      const impacts = new Map<number, Contact>()
      for (let sub = 0; sub < divisions; sub++) {
        for (const { body } of frames) {
          if (body.type === "fixed") continue
          const acc = body.type === "dynamic" ? this.gravity : zero
          for (let axis = 0; axis < 3; axis++) {
            body.position[axis] += dt * (body.velocity[axis] + 0.5 * acc[axis] * dt)
            body.velocity[axis] += acc[axis] * dt
          }
        }
        const constraints: Constraint[] = []
        const consider = (low: number, high: number) => {
          const a = frames[low],
            b = frames[high]
          const hit = collide(a, b)
          if (!hit) return
          // Preserve dynamic-body order, then neighbor order, for sequential impulses.
          const key = low * frames.length + high
          const order = a.body.type === "dynamic" ? key : high * frames.length + low
          constraints.push(
            new Constraint(a.body, b.body, hit.normal, hit.penetration, key, order, this.gravity, dt),
          )
        }
        if (sweep) {
          sweep.run(consider)
          constraints.sort((a, b) => a.order - b.order)
        } else {
          for (const x of dynamic) {
            for (let y = 0; y < frames.length; y++) {
              if (x === y || (y < x && frames[y].body.type === "dynamic")) continue
              consider(Math.min(x, y), Math.max(x, y))
            }
          }
        }
        for (const c of constraints) c.warmStart(this.supports.get(c.key))
        this.supports.clear()
        for (let pass = 0; pass < this.iterations; pass++) for (const c of constraints) c.solve()
        for (const c of constraints) this.supports.set(c.key, c)
        for (const { a, b, normal, penetration, impulse, key } of constraints) {
          const prior = impacts.get(key)
          impacts.set(key, {
            a,
            b,
            normal,
            penetration: Math.max(penetration, prior?.penetration ?? 0),
            impulse: impulse + (prior?.impulse ?? 0),
          })
        }
      }
      this.latest = [...impacts.values()]
      this.steps++
    }
    return this
  }
}
