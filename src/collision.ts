import type { RigidBody, Vec3 } from "./body.js"

const tolerance = 1e-9

/** Orientation and world-space half bounds are constant through all internal substeps. */
export class Frame {
  readonly cos: number
  readonly sin: number
  readonly half: Vec3
  readonly extent: number
  constructor(readonly body: RigidBody) {
    this.cos = Math.cos(body.yaw)
    this.sin = Math.sin(body.yaw)
    const s = body.shape
    if (s.type === "sphere") {
      this.extent = s.radius
      this.half = [s.radius, s.radius, s.radius]
    } else {
      const [x, y, z] = s.halfExtents
      const c = Math.abs(this.cos),
        t = Math.abs(this.sin)
      this.extent = Math.min(x, y, z)
      this.half = [c * x + t * y, t * x + c * y, z]
    }
  }
}

interface Hit {
  normal: Vec3
  penetration: number
}

function sphereBox(
  box: Frame,
  h: Readonly<Vec3>,
  sphere: RigidBody,
  radius: number,
  sign: number,
): Hit | undefined {
  const p = sphere.position,
    b = box.body.position,
    c = box.cos,
    s = box.sin
  const x = (p[0] - b[0]) * c + (p[1] - b[1]) * s
  const y = (p[1] - b[1]) * c - (p[0] - b[0]) * s
  const z = p[2] - b[2]
  const excess = (d: number, half: number) => d - Math.max(-half, Math.min(half, d))
  let nx = excess(x, h[0]),
    ny = excess(y, h[1]),
    nz = excess(z, h[2])
  const distance = Math.hypot(nx, ny, nz)
  if (distance > radius + tolerance) return
  let depth = radius - distance
  if (distance > 0) {
    nx /= distance
    ny /= distance
    nz /= distance
  } else {
    // At an interior center the closest point is the center itself.
    // Pick the nearest face and include the full radius in the separation.
    const dx = h[0] - Math.abs(x),
      dy = h[1] - Math.abs(y),
      dz = h[2] - Math.abs(z)
    if (dz <= dx && dz <= dy) nz = z < 0 ? -1 : 1
    else if (dx <= dy) nx = x < 0 ? -1 : 1
    else ny = y < 0 ? -1 : 1
    depth += Math.min(dx, dy, dz)
  }
  return {
    normal: [sign * (nx * c - ny * s), sign * (nx * s + ny * c), sign * nz],
    penetration: Math.max(0, depth),
  }
}

export function collide(a: Frame, b: Frame): Hit | undefined {
  const p = a.body.position,
    q = b.body.position
  const dx = q[0] - p[0],
    dy = q[1] - p[1],
    dz = q[2] - p[2]
  if (
    Math.abs(dx) > a.half[0] + b.half[0] + tolerance ||
    Math.abs(dy) > a.half[1] + b.half[1] + tolerance ||
    Math.abs(dz) > a.half[2] + b.half[2] + tolerance
  )
    return
  const first = a.body.shape,
    second = b.body.shape
  if (first.type === "sphere") {
    if (second.type === "box") return sphereBox(b, second.halfExtents, a.body, first.radius, -1)
    const r = first.radius + second.radius,
      d = Math.hypot(dx, dy, dz)
    if (d > r + tolerance) return
    return { normal: d > 0 ? [dx / d, dy / d, dz / d] : [1, 0, 0], penetration: Math.max(0, r - d) }
  }
  if (second.type === "sphere") return sphereBox(a, first.halfExtents, b.body, second.radius, 1)

  // Yaw-only boxes share the vertical axis. The two horizontal axes of
  // each box, plus Z, form the complete separating-axis test.
  const h = first.halfExtents,
    k = second.halfExtents
  let depth = h[2] + k[2] - Math.abs(dz)
  let normal: Vec3 = [0, 0, dz < 0 ? -1 : 1]
  function axis(x: number, y: number) {
    const ra = h[0] * Math.abs(x * a.cos + y * a.sin) + h[1] * Math.abs(y * a.cos - x * a.sin)
    const rb = k[0] * Math.abs(x * b.cos + y * b.sin) + k[1] * Math.abs(y * b.cos - x * b.sin)
    const projection = dx * x + dy * y
    const overlap = ra + rb - Math.abs(projection)
    if (overlap < -tolerance) return false
    if (overlap < depth) {
      depth = overlap
      normal = projection < 0 ? [-x, -y, 0] : [x, y, 0]
    }
    return true
  }
  if (!axis(a.cos, a.sin) || !axis(-a.sin, a.cos) || !axis(b.cos, b.sin) || !axis(-b.sin, b.cos)) return
  return { normal, penetration: Math.max(depth, 0) }
}
