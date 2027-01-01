export type Vec3 = [number, number, number]
export type Shape =
  | { readonly type: "sphere"; readonly radius: number }
  | { readonly type: "box"; readonly halfExtents: Readonly<Vec3> }
export type BodyType = "dynamic" | "fixed" | "kinematic"

export interface BodyOptions<S extends Shape = Shape> {
  type?: BodyType
  shape: S
  position?: Readonly<Vec3>
  velocity?: Readonly<Vec3>
  /** Fixed rotation in radians about the Z axis. */
  yaw?: number
  mass?: number
  friction?: number
  restitution?: number
  enabled?: boolean
}

export function finite(n: number, label: string): number {
  if (!Number.isFinite(n)) throw new RangeError(label + " must be finite")
  return n
}

export function positive(n: number, label: string): number {
  if (finite(n, label) <= 0) throw new RangeError(label + " must be positive")
  return n
}

export function checkVector(v: Readonly<Vec3>, label: string): void {
  if (
    !Array.isArray(v) ||
    v.length !== 3 ||
    !Number.isFinite(v[0]) ||
    !Number.isFinite(v[1]) ||
    !Number.isFinite(v[2])
  ) {
    throw new TypeError(label + " must contain three finite coordinates")
  }
}

// A copy keeps the shape kind and normalized dimensions, dropping caller metadata.
type ShapeByType = { [S in Shape as S["type"]]: S }
type StoredShape<S extends Shape> = ShapeByType[S["type"]]

function copyShape<S extends Shape>(shape: S): StoredShape<S>
function copyShape(shape: Shape): Shape {
  if (shape?.type === "sphere")
    return Object.freeze({ type: "sphere", radius: positive(shape.radius, "radius") })
  if (shape?.type !== "box") throw new TypeError("Choose a sphere or box shape")
  const h = shape.halfExtents
  checkVector(h, "halfExtents")
  for (const extent of h) positive(extent, "halfExtents")
  return Object.freeze({ type: "box", halfExtents: Object.freeze([...h] as Vec3) })
}

export function validateState(body: RigidBody) {
  checkVector(body.position, "position")
  checkVector(body.velocity, "velocity")
  finite(body.yaw, "yaw")
  if (typeof body.enabled !== "boolean") throw new TypeError("enabled must be boolean")
  if (finite(body.friction, "friction") < 0) throw new RangeError("friction must be nonnegative")
  if (finite(body.restitution, "restitution") < 0 || body.restitution > 1)
    throw new RangeError("restitution must be between 0 and 1")
}

export class RigidBody<S extends Shape = Shape> {
  readonly type: BodyType
  readonly shape: StoredShape<S>
  readonly mass: number
  readonly inverseMass: number
  position: Vec3
  velocity: Vec3
  yaw: number
  friction: number
  restitution: number
  enabled: boolean

  constructor(options: BodyOptions<S>) {
    this.type = options.type ?? "dynamic"
    if (!["dynamic", "fixed", "kinematic"].includes(this.type)) throw new TypeError("Unknown body type")
    this.shape = copyShape(options.shape)
    this.mass = positive(options.mass ?? 1, "mass")
    this.inverseMass = this.type === "dynamic" ? finite(1 / this.mass, "inverse mass") : 0
    const position = options.position ?? [0, 0, 0],
      velocity = options.velocity ?? [0, 0, 0]
    checkVector(position, "position")
    checkVector(velocity, "velocity")
    this.position = [...position]
    this.velocity = [...velocity]
    this.yaw = options.yaw ?? 0
    this.friction = options.friction ?? 0.5
    this.restitution = options.restitution ?? 0
    this.enabled = options.enabled ?? true
    validateState(this)
  }

  /** Apply an instantaneous change of linear momentum at the center of mass. */
  applyImpulse(impulse: Readonly<Vec3>): this {
    checkVector(impulse, "impulse")
    if (this.enabled && this.inverseMass) {
      for (let i = 0; i < 3; i++) this.velocity[i] += impulse[i] * this.inverseMass
    }
    return this
  }
}
