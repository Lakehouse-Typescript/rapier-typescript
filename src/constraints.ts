import { RigidBody, type Vec3 } from "./body.js"

export const zero: Vec3 = [0, 0, 0]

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

export class Constraint {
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
