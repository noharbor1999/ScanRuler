// SPDX-License-Identifier: AGPL-3.0-only
// A raw point cloud as the measuring pipeline needs it: a neighbour graph
// in place of a mesh's edges, normals from the file or from the local
// surface, and a typical spacing the viewport sizes its points by.
//
// Neighbours are found on a uniform grid whose cell is the cloud's own
// spacing, so a scan of a few hundred thousand points is a handful of
// passes rather than a search of every point against every other. The
// graph is undirected: region growing walks it the way it walks a mesh.

import type { Words } from '../../i18n'
import { msg } from '../../i18n'
import { symmetricEigen3 } from '../fit/linalg'
import { extentOf } from './bounds'

/** Neighbours kept per point for growing and for the normal. Twelve is
 *  enough to pin a plane on a regular scan and few enough that a corner
 *  does not pull a neighbour from the face around it. */
export const CLOUD_NEIGHBOURS = 12

/** How many points the spacing is read from. A sample this size is stable
 *  on a scan of any density, and cheap. */
const SPACING_SAMPLE = 512

export interface PointGrid {
  origin: [number, number, number]
  cell: number
  dims: [number, number, number]
  /** Points in each cell, CSR: offsets[c] .. offsets[c+1] in `list`. */
  offsets: Uint32Array
  list: Uint32Array
}

function cellIndex(grid: PointGrid, x: number, y: number, z: number): number {
  const ix = Math.min(grid.dims[0] - 1, Math.max(0, Math.floor((x - grid.origin[0]) / grid.cell)))
  const iy = Math.min(grid.dims[1] - 1, Math.max(0, Math.floor((y - grid.origin[1]) / grid.cell)))
  const iz = Math.min(grid.dims[2] - 1, Math.max(0, Math.floor((z - grid.origin[2]) / grid.cell)))
  return (iz * grid.dims[1] + iy) * grid.dims[0] + ix
}

/** A uniform grid over the points, cells about `cell` across. */
export function buildPointGrid(positions: Float32Array, vertexCount: number, cell: number): PointGrid {
  const { min, max } = extentOf(positions, vertexCount)
  const size = Math.max(cell, 1e-9)
  const dims: [number, number, number] = [
    Math.max(1, Math.ceil((max[0] - min[0]) / size) + 1),
    Math.max(1, Math.ceil((max[1] - min[1]) / size) + 1),
    Math.max(1, Math.ceil((max[2] - min[2]) / size) + 1),
  ]
  // A cloud stretched along one axis can ask for more cells than there are
  // points; coarsen until the table stays in hand.
  let cells = dims[0] * dims[1] * dims[2]
  let used = size
  while (cells > Math.max(vertexCount * 4, 1 << 20) && used < 1e12) {
    used *= 2
    dims[0] = Math.max(1, Math.ceil((max[0] - min[0]) / used) + 1)
    dims[1] = Math.max(1, Math.ceil((max[1] - min[1]) / used) + 1)
    dims[2] = Math.max(1, Math.ceil((max[2] - min[2]) / used) + 1)
    cells = dims[0] * dims[1] * dims[2]
  }
  const grid: PointGrid = { origin: [min[0], min[1], min[2]], cell: used, dims, offsets: new Uint32Array(cells + 1), list: new Uint32Array(vertexCount) }
  for (let v = 0; v < vertexCount; v++) {
    grid.offsets[cellIndex(grid, positions[v * 3], positions[v * 3 + 1], positions[v * 3 + 2]) + 1]++
  }
  for (let c = 0; c < cells; c++) grid.offsets[c + 1] += grid.offsets[c]
  const cursor = grid.offsets.slice(0, cells)
  for (let v = 0; v < vertexCount; v++) {
    const c = cellIndex(grid, positions[v * 3], positions[v * 3 + 1], positions[v * 3 + 2])
    grid.list[cursor[c]++] = v
  }
  return grid
}

/** Visit every point in the cells that overlap the box. */
export function forPointsInBox(
  grid: PointGrid,
  positions: Float32Array,
  min: [number, number, number],
  max: [number, number, number],
  visit: (v: number) => void,
): void {
  const ix0 = Math.min(grid.dims[0] - 1, Math.max(0, Math.floor((min[0] - grid.origin[0]) / grid.cell)))
  const iy0 = Math.min(grid.dims[1] - 1, Math.max(0, Math.floor((min[1] - grid.origin[1]) / grid.cell)))
  const iz0 = Math.min(grid.dims[2] - 1, Math.max(0, Math.floor((min[2] - grid.origin[2]) / grid.cell)))
  const ix1 = Math.min(grid.dims[0] - 1, Math.max(0, Math.floor((max[0] - grid.origin[0]) / grid.cell)))
  const iy1 = Math.min(grid.dims[1] - 1, Math.max(0, Math.floor((max[1] - grid.origin[1]) / grid.cell)))
  const iz1 = Math.min(grid.dims[2] - 1, Math.max(0, Math.floor((max[2] - grid.origin[2]) / grid.cell)))
  for (let iz = iz0; iz <= iz1; iz++) {
    for (let iy = iy0; iy <= iy1; iy++) {
      for (let ix = ix0; ix <= ix1; ix++) {
        const c = (iz * grid.dims[1] + iy) * grid.dims[0] + ix
        for (let i = grid.offsets[c]; i < grid.offsets[c + 1]; i++) visit(grid.list[i])
      }
    }
  }
  void positions
}

/** The nearest other point to `v`, by growing a box until one is found. */
function nearestDistance(grid: PointGrid, positions: Float32Array, v: number, vertexCount: number): number {
  const x = positions[v * 3], y = positions[v * 3 + 1], z = positions[v * 3 + 2]
  let best = Infinity
  for (let ring = 1; ring <= 8; ring++) {
    const r = grid.cell * ring
    forPointsInBox(grid, positions, [x - r, y - r, z - r], [x + r, y + r, z + r], (w) => {
      if (w === v) return
      const dx = positions[w * 3] - x, dy = positions[w * 3 + 1] - y, dz = positions[w * 3 + 2] - z
      const d2 = dx * dx + dy * dy + dz * dz
      if (d2 < best) best = d2
    })
    if (best < Infinity) break
  }
  if (best === Infinity) {
    for (let w = 0; w < vertexCount; w++) {
      if (w === v) continue
      const dx = positions[w * 3] - x, dy = positions[w * 3 + 1] - y, dz = positions[w * 3 + 2] - z
      const d2 = dx * dx + dy * dy + dz * dz
      if (d2 < best) best = d2
    }
  }
  return Math.sqrt(best)
}

/** Typical nearest-neighbour distance of the cloud, from a sample. */
export function cloudSpacing(positions: Float32Array, vertexCount: number, grid?: PointGrid): number {
  if (vertexCount < 2) return 1
  const g = grid ?? buildPointGrid(positions, vertexCount, roughCell(positions, vertexCount))
  const step = Math.max(1, Math.floor(vertexCount / SPACING_SAMPLE))
  const samples: number[] = []
  for (let v = 0; v < vertexCount; v += step) {
    const d = nearestDistance(g, positions, v, vertexCount)
    if (Number.isFinite(d) && d > 0) samples.push(d)
  }
  if (samples.length === 0) return roughCell(positions, vertexCount)
  samples.sort((a, b) => a - b)
  return samples[Math.floor(samples.length / 2)]
}

function roughCell(positions: Float32Array, vertexCount: number): number {
  const { min, max } = extentOf(positions, vertexCount)
  const diag = Math.hypot(max[0] - min[0], max[1] - min[1], max[2] - min[2])
  return Math.max(diag / Math.max(Math.cbrt(vertexCount), 1), 1e-9)
}

/** k nearest neighbours of every point, as a CSR adjacency. */
export function cloudAdjacency(
  positions: Float32Array,
  vertexCount: number,
  k = CLOUD_NEIGHBOURS,
  onProgress?: (text: Words) => void,
): { offsets: Uint32Array; list: Uint32Array; spacing: number; grid: PointGrid } {
  const spacing = cloudSpacing(positions, vertexCount)
  const grid = buildPointGrid(positions, vertexCount, Math.max(spacing, 1e-9))
  const kk = Math.min(k, Math.max(0, vertexCount - 1))
  const directed = new Uint32Array(vertexCount * kk)
  const found = new Uint8Array(vertexCount)
  const bestD = new Float64Array(kk)
  const bestI = new Int32Array(kk)

  for (let v = 0; v < vertexCount; v++) {
    bestD.fill(Infinity)
    bestI.fill(-1)
    const x = positions[v * 3], y = positions[v * 3 + 1], z = positions[v * 3 + 2]
    const consider = (w: number) => {
      if (w === v) return
      const dx = positions[w * 3] - x, dy = positions[w * 3 + 1] - y, dz = positions[w * 3 + 2] - z
      const d2 = dx * dx + dy * dy + dz * dz
      if (d2 >= bestD[kk - 1]) return
      let at = kk - 1
      while (at > 0 && d2 < bestD[at - 1]) {
        bestD[at] = bestD[at - 1]
        bestI[at] = bestI[at - 1]
        at--
      }
      bestD[at] = d2
      bestI[at] = w
    }
    for (let ring = 1; ring <= 12 && (bestI[kk - 1] < 0 || Math.sqrt(bestD[kk - 1]) > grid.cell * ring); ring++) {
      const r = grid.cell * ring
      forPointsInBox(grid, positions, [x - r, y - r, z - r], [x + r, y + r, z + r], consider)
    }
    if (bestI[kk - 1] < 0) {
      for (let w = 0; w < vertexCount; w++) consider(w)
    }
    let n = 0
    for (let i = 0; i < kk; i++) {
      if (bestI[i] >= 0) directed[v * kk + n++] = bestI[i]
    }
    found[v] = n
    if (onProgress && (v & 0x3fff) === 0 && v > 0) {
      onProgress(msg('parse.progress.cloud.neighbours', { percent: Math.round((v / vertexCount) * 100) }))
    }
  }

  // Undirected: a neighbour lists the point back, so growing walks either way.
  const extra = new Uint32Array(vertexCount)
  for (let v = 0; v < vertexCount; v++) {
    for (let i = 0; i < found[v]; i++) extra[directed[v * kk + i]]++
  }
  const offsets = new Uint32Array(vertexCount + 1)
  for (let v = 0; v < vertexCount; v++) offsets[v + 1] = offsets[v] + found[v] + extra[v]
  const list = new Uint32Array(offsets[vertexCount])
  const cursor = offsets.slice(0, vertexCount)
  const seen = (v: number, w: number) => {
    for (let e = offsets[v]; e < cursor[v]; e++) if (list[e] === w) return true
    return false
  }
  for (let v = 0; v < vertexCount; v++) {
    for (let i = 0; i < found[v]; i++) {
      const w = directed[v * kk + i]
      if (!seen(v, w)) list[cursor[v]++] = w
      if (!seen(w, v)) list[cursor[w]++] = v
    }
  }
  // Neighbours written onto `w` after `v`'s own range was filled can leave
  // holes; compact.
  const compactOff = new Uint32Array(vertexCount + 1)
  let write = 0
  const compact = new Uint32Array(list.length)
  for (let v = 0; v < vertexCount; v++) {
    compactOff[v] = write
    for (let e = offsets[v]; e < cursor[v]; e++) compact[write++] = list[e]
  }
  compactOff[vertexCount] = write
  return { offsets: compactOff, list: compact.subarray(0, write), spacing, grid }
}

/** Unit normals from the file, or from a plane through each point's
 *  neighbours. Oriented so neighbouring normals agree, then so most of
 *  them face away from the cloud's centre. */
export function cloudNormals(
  positions: Float32Array,
  vertexCount: number,
  adjOffsets: Uint32Array,
  adjList: Uint32Array,
  given?: Float32Array,
): Float32Array {
  const normals = new Float32Array(vertexCount * 3)
  if (given && given.length === vertexCount * 3) {
    for (let v = 0; v < vertexCount; v++) {
      const i = v * 3
      const len = Math.hypot(given[i], given[i + 1], given[i + 2])
      if (len > 1e-12) {
        normals[i] = given[i] / len
        normals[i + 1] = given[i + 1] / len
        normals[i + 2] = given[i + 2] / len
      } else {
        normals[i + 2] = 1
      }
    }
  } else {
    const cov = new Float64Array(9)
    for (let v = 0; v < vertexCount; v++) {
      let cx = positions[v * 3], cy = positions[v * 3 + 1], cz = positions[v * 3 + 2]
      let n = 1
      const end = adjOffsets[v + 1]
      for (let e = adjOffsets[v]; e < end; e++) {
        const w = adjList[e]
        cx += positions[w * 3]
        cy += positions[w * 3 + 1]
        cz += positions[w * 3 + 2]
        n++
      }
      cx /= n
      cy /= n
      cz /= n
      cov.fill(0)
      const add = (x: number, y: number, z: number) => {
        const dx = x - cx, dy = y - cy, dz = z - cz
        cov[0] += dx * dx
        cov[1] += dx * dy
        cov[2] += dx * dz
        cov[4] += dy * dy
        cov[5] += dy * dz
        cov[8] += dz * dz
      }
      add(positions[v * 3], positions[v * 3 + 1], positions[v * 3 + 2])
      for (let e = adjOffsets[v]; e < end; e++) {
        const w = adjList[e]
        add(positions[w * 3], positions[w * 3 + 1], positions[w * 3 + 2])
      }
      cov[3] = cov[1]
      cov[6] = cov[2]
      cov[7] = cov[5]
      const { vectors } = symmetricEigen3(cov)
      const nrm = vectors[0]
      const i = v * 3
      normals[i] = nrm[0]
      normals[i + 1] = nrm[1]
      normals[i + 2] = nrm[2]
    }
  }
  orientCloudNormals(positions, normals, vertexCount, adjOffsets, adjList)
  return normals
}

/** Flip normals so neighbours agree, then so the majority face outward
 *  from the centroid — a scan of a part is seen from outside. */
function orientCloudNormals(
  positions: Float32Array,
  normals: Float32Array,
  vertexCount: number,
  adjOffsets: Uint32Array,
  adjList: Uint32Array,
): void {
  const seen = new Uint8Array(vertexCount)
  const queue = new Int32Array(vertexCount)
  for (let seed = 0; seed < vertexCount; seed++) {
    if (seen[seed]) continue
    let head = 0, tail = 0
    queue[tail++] = seed
    seen[seed] = 1
    while (head < tail) {
      const v = queue[head++]
      const nx = normals[v * 3], ny = normals[v * 3 + 1], nz = normals[v * 3 + 2]
      const end = adjOffsets[v + 1]
      for (let e = adjOffsets[v]; e < end; e++) {
        const w = adjList[e]
        if (seen[w]) continue
        seen[w] = 1
        queue[tail++] = w
        if (normals[w * 3] * nx + normals[w * 3 + 1] * ny + normals[w * 3 + 2] * nz < 0) {
          normals[w * 3] *= -1
          normals[w * 3 + 1] *= -1
          normals[w * 3 + 2] *= -1
        }
      }
    }
  }
  let cx = 0, cy = 0, cz = 0
  for (let v = 0; v < vertexCount; v++) {
    cx += positions[v * 3]
    cy += positions[v * 3 + 1]
    cz += positions[v * 3 + 2]
  }
  cx /= vertexCount
  cy /= vertexCount
  cz /= vertexCount
  let outward = 0
  for (let v = 0; v < vertexCount; v++) {
    const dx = positions[v * 3] - cx, dy = positions[v * 3 + 1] - cy, dz = positions[v * 3 + 2] - cz
    outward += normals[v * 3] * dx + normals[v * 3 + 1] * dy + normals[v * 3 + 2] * dz
  }
  if (outward < 0) {
    for (let i = 0; i < normals.length; i++) normals[i] *= -1
  }
}

/** The point nearest the ray, within `reach` of it, or null. Walks the
 *  grid along the ray so a hover is not a pass over every point. */
export function nearestPointToRay(
  positions: Float32Array,
  vertexCount: number,
  grid: PointGrid,
  origin: [number, number, number],
  dir: [number, number, number],
  reach: number,
): { vertex: number; distance: number; along: number } | null {
  const len = Math.hypot(dir[0], dir[1], dir[2])
  if (!(len > 0) || vertexCount === 0) return null
  const dx = dir[0] / len, dy = dir[1] / len, dz = dir[2] / len
  const { min, max } = extentOf(positions, vertexCount)
  // Clip the ray to the cloud's box, grown by `reach`.
  let t0 = 0, t1 = Infinity
  for (let k = 0; k < 3; k++) {
    const o = origin[k], d = k === 0 ? dx : k === 1 ? dy : dz
    const lo = min[k] - reach, hi = max[k] + reach
    if (Math.abs(d) < 1e-15) {
      if (o < lo || o > hi) return null
      continue
    }
    let a = (lo - o) / d, b = (hi - o) / d
    if (a > b) { const s = a; a = b; b = s }
    t0 = Math.max(t0, a)
    t1 = Math.min(t1, b)
    if (t0 > t1) return null
  }
  const step = Math.max(grid.cell, reach)
  let best = -1
  let bestPerp = reach
  let bestAlong = Infinity
  const seen = new Set<number>()
  for (let t = t0; t <= t1 + step; t += step) {
    const px = origin[0] + dx * t, py = origin[1] + dy * t, pz = origin[2] + dz * t
    forPointsInBox(grid, positions, [px - reach, py - reach, pz - reach], [px + reach, py + reach, pz + reach], (v) => {
      if (seen.has(v)) return
      seen.add(v)
      const vx = positions[v * 3] - origin[0]
      const vy = positions[v * 3 + 1] - origin[1]
      const vz = positions[v * 3 + 2] - origin[2]
      const along = vx * dx + vy * dy + vz * dz
      if (along < 0) return
      const perp = Math.hypot(vx - dx * along, vy - dy * along, vz - dz * along)
      if (perp < bestPerp - 1e-12 || (Math.abs(perp - bestPerp) <= 1e-12 && along < bestAlong)) {
        best = v
        bestPerp = perp
        bestAlong = along
      }
    })
  }
  return best < 0 ? null : { vertex: best, distance: bestPerp, along: bestAlong }
}
