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
import { zero, Constraint } from "./constraints.js"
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
