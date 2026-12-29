import { checkVector, finite, type RigidBody, type Vec3 } from "./body.js"

export interface RayOptions {
  /** Skip a body containing the sensor origin. */
  exclude?: RigidBody
}

export interface RayHit {
  readonly body: RigidBody
  /** Meters along the normalized ray. */
  readonly distance: number
  readonly point: Vec3
  /** Outward unit normal. A ray beginning inside or on a body has a zero normal. */
  readonly normal: Vec3
}

function sphere(x: number, y: number, z: number, d: Vec3, r: number, limit: number) {
  if (Math.hypot(x, y, z) <= r) return { distance: 0, normal: [0, 0, 0] as Vec3 }
  const dot = -(x * d[0] + y * d[1] + z * d[2])
  if (dot < 0 || dot > limit + r) return
  // The cross product gives the perpendicular distance even for distant, small targets.
  const side = Math.hypot(y * d[2] - z * d[1], z * d[0] - x * d[2], x * d[1] - y * d[0])
  if (side > r) return
  const distance = Math.max(0, dot - Math.sqrt((r - side) * (r + side)))
  if (distance > limit) return
  const normal: Vec3 = [(x + distance * d[0]) / r, (y + distance * d[1]) / r, (z + distance * d[2]) / r]
  return { distance, normal }
}

function box(x: number, y: number, z: number, d: Vec3, h: Readonly<Vec3>, yaw: number, limit: number) {
  // Intersect three slabs in box space and rotate the entering face normal back to world space.
  const c = Math.cos(yaw),
    s = Math.sin(yaw)
  const origin = [c * x + s * y, c * y - s * x, z]
  const direction = [c * d[0] + s * d[1], c * d[1] - s * d[0], d[2]]
  let near = 0,
    far = limit,
    axis = -1
  for (let i = 0; i < 3; i++) {
    const v = direction[i]
    if (Math.abs(v) < 1e-15) {
      if (Math.abs(origin[i]) > h[i]) return
      continue
    }
    const left = (-h[i] - origin[i]) / v,
      right = (h[i] - origin[i]) / v
    const entry = Math.min(left, right)
    if (entry > near) {
      near = entry
      axis = i
    }
    far = Math.min(far, Math.max(left, right))
    if (near > far) return
  }
  const normal: Vec3 = [0, 0, 0]
  if (axis >= 0) {
    const sign = -Math.sign(direction[axis])
    if (axis === 0) {
      normal[0] = sign * c
      normal[1] = sign * s
    } else if (axis === 1) {
      normal[0] = -sign * s
      normal[1] = sign * c
    } else normal[2] = sign
  }
  return { distance: near, normal }
}

export function rayQuery(
  bodies: readonly RigidBody[],
  origin: Readonly<Vec3>,
  direction: Readonly<Vec3>,
  maxDistance: number,
  options: RayOptions,
): RayHit | null {
  checkVector(origin, "origin")
  checkVector(direction, "direction")
  if (finite(maxDistance, "maxDistance") < 0) throw new RangeError("maxDistance must be nonnegative")
  // Rescale before normalization so both tiny and very large direction vectors work.
  const scale = Math.max(Math.abs(direction[0]), Math.abs(direction[1]), Math.abs(direction[2]))
  if (scale === 0) throw new RangeError("direction must be nonzero")
  const d: Vec3 = [direction[0] / scale, direction[1] / scale, direction[2] / scale]
  const length = Math.hypot(...d)
  for (let i = 0; i < 3; i++) d[i] /= length
  let nearest: RayHit | null = null
  for (const body of bodies) {
    if (!body.enabled || body === options.exclude) continue
    checkVector(body.position, "position")
    const x = origin[0] - body.position[0],
      y = origin[1] - body.position[1],
      z = origin[2] - body.position[2]
    const shape = body.shape
    const hit =
      shape.type === "sphere"
        ? sphere(x, y, z, d, shape.radius, maxDistance)
        : box(x, y, z, d, shape.halfExtents, finite(body.yaw, "yaw"), maxDistance)
    if (!hit || (nearest && hit.distance >= nearest.distance)) continue
    const { distance, normal } = hit
    const point: Vec3 = [
      origin[0] + d[0] * distance,
      origin[1] + d[1] * distance,
      origin[2] + d[2] * distance,
    ]
    nearest = { body, distance, normal, point }
    maxDistance = distance
    if (!distance) break
  }
  return nearest
}
