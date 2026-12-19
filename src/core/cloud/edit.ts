// SPDX-License-Identifier: AGPL-3.0-only
// Edits of a raw point cloud: the table it was scanned on, stray points,
// a coarser voxel grid, and which points a selection keeps. Pure arrays,
// so a test and the mesh worker run the same code. A neighbour graph is
// the one region growing already built (geometry/pointCloud).

import type { MeshGraph, Vec3 } from '../types'
import { mulberry32 } from '../fit/ransac'
import { cloudAdjacency, cloudNormals, cloudSpacing } from '../geometry/pointCloud'

export interface CloudPlane {
  nx: number
  ny: number
  nz: number
  /** n·p = d, |n| = 1, the normal pointing into the object. */
  d: number
}

export interface CloudPoints {
  positions: Float32Array
  normals: Float32Array
}

/** Points whose bit in `keep` is set, in the same order. */
export function filterCloud(positions: Float32Array, normals: Float32Array, keep: Uint8Array): CloudPoints {
  let n = 0
  const count = positions.length / 3
  for (let v = 0; v < count; v++) if (keep[v]) n++
  const outP = new Float32Array(n * 3)
  const outN = new Float32Array(n * 3)
  let w = 0
  for (let v = 0; v < count; v++) {
    if (!keep[v]) continue
    outP.set(positions.subarray(v * 3, v * 3 + 3), w * 3)
    outN.set(normals.subarray(v * 3, v * 3 + 3), w * 3)
    w++
  }
  return { positions: outP, normals: outN }
}

/** One point per voxel: the mean of the points that fell in it, and the
 *  mean of their normals. `size` is the voxel edge in millimetres. */
export function voxelDownsample(positions: Float32Array, normals: Float32Array, size: number): CloudPoints {
  const count = positions.length / 3
  const cell = Math.max(size, 1e-6)
  const buckets = new Map<string, { sx: number; sy: number; sz: number; nx: number; ny: number; nz: number; n: number }>()
  for (let v = 0; v < count; v++) {
    const x = positions[v * 3], y = positions[v * 3 + 1], z = positions[v * 3 + 2]
    const key = `${Math.floor(x / cell)},${Math.floor(y / cell)},${Math.floor(z / cell)}`
    let b = buckets.get(key)
    if (!b) {
      b = { sx: 0, sy: 0, sz: 0, nx: 0, ny: 0, nz: 0, n: 0 }
      buckets.set(key, b)
    }
    b.sx += x
    b.sy += y
    b.sz += z
    b.nx += normals[v * 3]
    b.ny += normals[v * 3 + 1]
    b.nz += normals[v * 3 + 2]
    b.n++
  }
  const outP = new Float32Array(buckets.size * 3)
  const outN = new Float32Array(buckets.size * 3)
  let w = 0
  for (const b of buckets.values()) {
    outP[w] = b.sx / b.n
    outP[w + 1] = b.sy / b.n
    outP[w + 2] = b.sz / b.n
    const len = Math.hypot(b.nx, b.ny, b.nz)
    if (len > 1e-12) {
      outN[w] = b.nx / len
      outN[w + 1] = b.ny / len
      outN[w + 2] = b.nz / len
    } else outN[w + 2] = 1
    w += 3
  }
  return { positions: outP, normals: outN }
}

/** Connected components of the neighbour graph, largest first. */
export function cloudComponents(g: Pick<MeshGraph, 'adjOffsets' | 'adjList' | 'vertexCount'>): Uint32Array[] {
  const seen = new Uint8Array(g.vertexCount)
  const parts: Uint32Array[] = []
  const queue = new Int32Array(g.vertexCount)
  for (let seed = 0; seed < g.vertexCount; seed++) {
    if (seen[seed]) continue
    let head = 0
    let tail = 0
    queue[tail++] = seed
    seen[seed] = 1
    const ids: number[] = []
    while (head < tail) {
      const v = queue[head++]
      ids.push(v)
      for (let e = g.adjOffsets[v]; e < g.adjOffsets[v + 1]; e++) {
        const w = g.adjList[e]
        if (seen[w]) continue
        seen[w] = 1
        queue[tail++] = w
      }
    }
    parts.push(Uint32Array.from(ids))
  }
  parts.sort((a, b) => b.length - a.length)
  return parts
}

/** The largest connected piece — the object, when the table and the
 *  specks are smaller pieces of their own. */
export function largestComponent(g: Pick<MeshGraph, 'adjOffsets' | 'adjList' | 'vertexCount'>): Uint32Array {
  return cloudComponents(g)[0] ?? new Uint32Array(0)
}

/** Every point reached from `seeds` across the neighbour graph. */
export function connectedTo(g: Pick<MeshGraph, 'adjOffsets' | 'adjList' | 'vertexCount'>, seeds: ArrayLike<number>): Uint32Array {
  const seen = new Uint8Array(g.vertexCount)
  const queue: number[] = []
  for (let i = 0; i < seeds.length; i++) {
    const s = seeds[i]
    if (s < 0 || s >= g.vertexCount || seen[s]) continue
    seen[s] = 1
    queue.push(s)
  }
  for (let head = 0; head < queue.length; head++) {
    const v = queue[head]
    for (let e = g.adjOffsets[v]; e < g.adjOffsets[v + 1]; e++) {
      const w = g.adjList[e]
      if (seen[w]) continue
      seen[w] = 1
      queue.push(w)
    }
  }
  return Uint32Array.from(queue)
}

/** Drop points whose neighbour distance is past `sigma` standard
 *  deviations, then drop components smaller than `minCluster`. */
export function removeOutliers(
  g: MeshGraph,
  sigma = 2.5,
  minCluster = 32,
): { points: CloudPoints; removed: number } {
  const count = g.vertexCount
  const dist = new Float64Array(count)
  let n = 0
  let sum = 0
  for (let v = 0; v < count; v++) {
    let acc = 0
    let k = 0
    const x = g.positions[v * 3], y = g.positions[v * 3 + 1], z = g.positions[v * 3 + 2]
    for (let e = g.adjOffsets[v]; e < g.adjOffsets[v + 1]; e++) {
      const w = g.adjList[e]
      const dx = g.positions[w * 3] - x
      const dy = g.positions[w * 3 + 1] - y
      const dz = g.positions[w * 3 + 2] - z
      acc += Math.hypot(dx, dy, dz)
      k++
    }
    if (k === 0) continue
    dist[v] = acc / k
    sum += dist[v]
    n++
  }
  const mean = n > 0 ? sum / n : 0
  let varSum = 0
  for (let v = 0; v < count; v++) if (dist[v] > 0) varSum += (dist[v] - mean) ** 2
  const std = n > 1 ? Math.sqrt(varSum / (n - 1)) : 0
  const limit = mean + Math.max(sigma, 0) * std
  const keep = new Uint8Array(count)
  for (let v = 0; v < count; v++) keep[v] = dist[v] === 0 || dist[v] <= limit ? 1 : 0
  if (minCluster > 1) {
    const parts = cloudComponents(g)
    for (const part of parts) {
      let alive = 0
      for (let i = 0; i < part.length; i++) if (keep[part[i]]) alive++
      if (alive < minCluster) for (let i = 0; i < part.length; i++) keep[part[i]] = 0
    }
  }
  const points = filterCloud(g.positions, g.normals, keep)
  return { points, removed: count - points.positions.length / 3 }
}

function planeOf(positions: Float32Array, a: number, b: number, c: number): CloudPlane | null {
  const ax = positions[a * 3], ay = positions[a * 3 + 1], az = positions[a * 3 + 2]
  const ux = positions[b * 3] - ax, uy = positions[b * 3 + 1] - ay, uz = positions[b * 3 + 2] - az
  const vx = positions[c * 3] - ax, vy = positions[c * 3 + 1] - ay, vz = positions[c * 3 + 2] - az
  let nx = uy * vz - uz * vy
  let ny = uz * vx - ux * vz
  let nz = ux * vy - uy * vx
  const len = Math.hypot(nx, ny, nz)
  if (!(len > 1e-9)) return null
  nx /= len
  ny /= len
  nz /= len
  return { nx, ny, nz, d: nx * ax + ny * ay + nz * az }
}

/** The scanning table: the plane a RANSAC pass finds with the most points
 *  on it, turned so the rest of the cloud lies on its positive side.
 *  Points with signed distance below `margin` are the table and the band
 *  just above it. */
export function findTable(g: MeshGraph, margin: number, seed = 1): { plane: CloudPlane; onTable: Uint8Array; count: number } | null {
  const count = g.vertexCount
  if (count < 20) return null
  const rand = mulberry32(seed)
  const band = Math.max(margin, g.bboxDiag * 0.002, 1e-4)
  let best: CloudPlane | null = null
  let bestIn = 0
  const trials = Math.min(80, count)
  for (let t = 0; t < trials; t++) {
    const a = Math.floor(rand() * count)
    const b = Math.floor(rand() * count)
    const c = Math.floor(rand() * count)
    const plane = planeOf(g.positions, a, b, c)
    if (!plane) continue
    let inn = 0
    // A stride keeps a large cloud's vote cheap; the winner is counted in full.
    const step = count > 20000 ? 8 : 1
    for (let v = 0; v < count; v += step) {
      const sd = plane.nx * g.positions[v * 3] + plane.ny * g.positions[v * 3 + 1] + plane.nz * g.positions[v * 3 + 2] - plane.d
      if (Math.abs(sd) <= band) inn++
    }
    if (inn > bestIn) {
      bestIn = inn
      best = plane
    }
  }
  if (!best || bestIn < 12) return null
  // The object sits on the positive side.
  let side = 0
  for (let v = 0; v < count; v += Math.max(1, Math.floor(count / 2000))) {
    side += best.nx * g.positions[v * 3] + best.ny * g.positions[v * 3 + 1] + best.nz * g.positions[v * 3 + 2] - best.d
  }
  if (side < 0) {
    best = { nx: -best.nx, ny: -best.ny, nz: -best.nz, d: -best.d }
  }
  const onTable = new Uint8Array(count)
  let n = 0
  for (let v = 0; v < count; v++) {
    const sd = best.nx * g.positions[v * 3] + best.ny * g.positions[v * 3 + 1] + best.nz * g.positions[v * 3 + 2] - best.d
    if (sd < margin) {
      onTable[v] = 1
      n++
    }
  }
  return { plane: best, onTable, count: n }
}

/** Drop the table `findTable` named. Refuses to drop nearly the whole cloud. */
export function removeTable(g: MeshGraph, margin: number): { points: CloudPoints; plane: CloudPlane; removed: number } | null {
  const found = findTable(g, margin)
  if (!found) return null
  if (found.count > g.vertexCount * 0.9) return null
  const keep = new Uint8Array(g.vertexCount)
  for (let v = 0; v < g.vertexCount; v++) keep[v] = found.onTable[v] ? 0 : 1
  return { points: filterCloud(g.positions, g.normals, keep), plane: found.plane, removed: found.count }
}

/** Normals again, from the neighbour graph — a cloud that arrived without
 *  them, or after an edit moved the points. */
export function reestimateNormals(positions: Float32Array): CloudPoints {
  const count = positions.length / 3
  const { offsets, list } = cloudAdjacency(positions, count)
  return { positions, normals: cloudNormals(positions, count, offsets, list) }
}

export function maskOf(count: number, vertices: ArrayLike<number>, keepThose: boolean): Uint8Array {
  const keep = new Uint8Array(count)
  if (keepThose) {
    for (let i = 0; i < vertices.length; i++) {
      const v = vertices[i]
      if (v >= 0 && v < count) keep[v] = 1
    }
  } else {
    keep.fill(1)
    for (let i = 0; i < vertices.length; i++) {
      const v = vertices[i]
      if (v >= 0 && v < count) keep[v] = 0
    }
  }
  return keep
}

/** A spacing the voxel field can offer as a starting size. */
export function suggestedVoxel(g: MeshGraph): number {
  return Math.max(cloudSpacing(g.positions, g.vertexCount) * 2, g.bboxDiag * 0.002)
}

export type { Vec3 }
