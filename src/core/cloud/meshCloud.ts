// SPDX-License-Identifier: AGPL-3.0-only
// A triangle mesh from an oriented point cloud: around each point, the
// neighbours that lie in its tangent plane are fanned into triangles, and
// a triangle is kept once, only when it is small and faces the same way
// as the point. Enough for Mesh Tools and the Reverse engineer to take
// over; a wrap there closes what the fan left open.

import type { MeshGraph } from '../types'
import { cloudSpacing } from '../geometry/pointCloud'

export interface CloudMesh {
  positions: Float32Array
  normals: Float32Array
  indices: Uint32Array
}

/** Triangles over the cloud's own vertices. `scale` is how many spacings
 *  a triangle's edge may span. */
export function meshFromCloud(g: MeshGraph, scale = 2.5): CloudMesh {
  const spacing = Math.max(cloudSpacing(g.positions, g.vertexCount), g.bboxDiag * 1e-4)
  const reach = spacing * scale
  const reach2 = reach * reach
  const seen = new Set<string>()
  const indices: number[] = []
  const p = g.positions
  const nrm = g.normals
  for (let v = 0; v < g.vertexCount; v++) {
    const vx = p[v * 3], vy = p[v * 3 + 1], vz = p[v * 3 + 2]
    const nx = nrm[v * 3], ny = nrm[v * 3 + 1], nz = nrm[v * 3 + 2]
    const ring: { w: number; ang: number }[] = []
    for (let e = g.adjOffsets[v]; e < g.adjOffsets[v + 1]; e++) {
      const w = g.adjList[e]
      const dx = p[w * 3] - vx, dy = p[w * 3 + 1] - vy, dz = p[w * 3 + 2] - vz
      if (dx * dx + dy * dy + dz * dz > reach2) continue
      // A tangent basis from the normal, so the angle is around it.
      const ax = Math.abs(nx) < 0.9 ? 1 : 0
      const ay = Math.abs(nx) < 0.9 ? 0 : 1
      const az = 0
      const ux = ay * nz - az * ny
      const uy = az * nx - ax * nz
      const uz = ax * ny - ay * nx
      const ul = Math.hypot(ux, uy, uz) || 1
      const tx = ux / ul, ty = uy / ul, tz = uz / ul
      const bx = ny * tz - nz * ty
      const by = nz * tx - nx * tz
      const bz = nx * ty - ny * tx
      ring.push({ w, ang: Math.atan2(dx * bx + dy * by + dz * bz, dx * tx + dy * ty + dz * tz) })
    }
    if (ring.length < 2) continue
    ring.sort((a, b) => a.ang - b.ang)
    for (let i = 0; i < ring.length; i++) {
      const a = ring[i].w
      const b = ring[(i + 1) % ring.length].w
      const abx = p[b * 3] - p[a * 3]
      const aby = p[b * 3 + 1] - p[a * 3 + 1]
      const abz = p[b * 3 + 2] - p[a * 3 + 2]
      if (abx * abx + aby * aby + abz * abz > reach2) continue
      const ux = p[a * 3] - vx, uy = p[a * 3 + 1] - vy, uz = p[a * 3 + 2] - vz
      const cx = uy * abz - uz * aby
      const cy = uz * abx - ux * abz
      const cz = ux * aby - uy * abx
      if (cx * nx + cy * ny + cz * nz <= 0) continue
      const key = [v, a, b].sort((x, y) => x - y).join(',')
      if (seen.has(key)) continue
      seen.add(key)
      indices.push(v, a, b)
    }
  }
  return { positions: p, normals: nrm, indices: Uint32Array.from(indices) }
}
