// SPDX-License-Identifier: AGPL-3.0-only
// Putting one point cloud onto another. A handful of picked pairs is
// Horn's absolute orientation (deviation/absoluteOrientation). With no
// pairs, the clouds' own principal frames give a coarse pose — the four
// right-handed ways to match their axes — and point-to-point ICP refines
// it. The same pose then carries the moving cloud onto the one that stays.

import { absoluteOrientation } from '../deviation/absoluteOrientation'
import { identityRigid, rigidApply, rigidCompose, rigidRotate, type Rigid } from '../deviation/rigid'
import { symmetricEigen3 } from '../fit/linalg'
import { buildPointGrid, forPointsInBox, type PointGrid } from '../geometry/pointCloud'
import type { Vec3 } from '../types'
import { voxelDownsample, type CloudPoints } from './edit'

function frameOf(positions: Float32Array): { c: Vec3; axes: [Vec3, Vec3, Vec3] } {
  const n = positions.length / 3
  const c: Vec3 = [0, 0, 0]
  for (let i = 0; i < n; i++) {
    c[0] += positions[i * 3]
    c[1] += positions[i * 3 + 1]
    c[2] += positions[i * 3 + 2]
  }
  c[0] /= n
  c[1] /= n
  c[2] /= n
  const cov = new Float64Array(9)
  for (let i = 0; i < n; i++) {
    const x = positions[i * 3] - c[0]
    const y = positions[i * 3 + 1] - c[1]
    const z = positions[i * 3 + 2] - c[2]
    cov[0] += x * x
    cov[1] += x * y
    cov[2] += x * z
    cov[4] += y * y
    cov[5] += y * z
    cov[8] += z * z
  }
  cov[3] = cov[1]
  cov[6] = cov[2]
  cov[7] = cov[5]
  const { vectors } = symmetricEigen3(cov)
  // Largest scatter last. Right-handed: the third axis is the cross product.
  const a = vectors[2]
  const b = vectors[1]
  const cx = a[1] * b[2] - a[2] * b[1]
  const cy = a[2] * b[0] - a[0] * b[2]
  const cz = a[0] * b[1] - a[1] * b[0]
  return { c, axes: [a, b, [cx, cy, cz]] }
}

function rigidFromFrames(
  from: { c: Vec3; axes: [Vec3, Vec3, Vec3] },
  to: { c: Vec3; axes: [Vec3, Vec3, Vec3] },
  signs: [number, number, number],
): Rigid {
  // Columns of R map `from` axes onto signed `to` axes.
  const r = new Float64Array(9)
  for (let col = 0; col < 3; col++) {
    const s = signs[col]
    for (let row = 0; row < 3; row++) r[row * 3 + col] = to.axes[col][row] * s
  }
  // det +1: if the signs flipped it, flip the last column back.
  const det =
    r[0] * (r[4] * r[8] - r[5] * r[7]) -
    r[1] * (r[3] * r[8] - r[5] * r[6]) +
    r[2] * (r[3] * r[7] - r[4] * r[6])
  if (det < 0) {
    r[2] *= -1
    r[5] *= -1
    r[8] *= -1
  }
  const rigid: Rigid = { r, t: new Float64Array(3) }
  const moved = new Float64Array(3)
  rigidApply(rigid, from.c[0], from.c[1], from.c[2], moved)
  rigid.t[0] = to.c[0] - moved[0]
  rigid.t[1] = to.c[1] - moved[1]
  rigid.t[2] = to.c[2] - moved[2]
  return rigid
}

function nearestOn(grid: PointGrid, positions: Float32Array, x: number, y: number, z: number, reach: number): number {
  let best = -1
  let bestD = reach * reach
  forPointsInBox(grid, positions, [x - reach, y - reach, z - reach], [x + reach, y + reach, z + reach], (v) => {
    const dx = positions[v * 3] - x
    const dy = positions[v * 3 + 1] - y
    const dz = positions[v * 3 + 2] - z
    const d2 = dx * dx + dy * dy + dz * dz
    if (d2 < bestD) {
      bestD = d2
      best = v
    }
  })
  return best
}

function sampleRms(moved: Float32Array, target: Float32Array, grid: PointGrid, reach: number): number {
  const n = moved.length / 3
  const step = Math.max(1, Math.floor(n / 800))
  let acc = 0
  let k = 0
  for (let i = 0; i < n; i += step) {
    const hit = nearestOn(grid, target, moved[i * 3], moved[i * 3 + 1], moved[i * 3 + 2], reach)
    if (hit < 0) continue
    const dx = target[hit * 3] - moved[i * 3]
    const dy = target[hit * 3 + 1] - moved[i * 3 + 1]
    const dz = target[hit * 3 + 2] - moved[i * 3 + 2]
    acc += dx * dx + dy * dy + dz * dz
    k++
  }
  return k === 0 ? Infinity : Math.sqrt(acc / k)
}

function applyToCloud(points: CloudPoints, rigid: Rigid): CloudPoints {
  const n = points.positions.length / 3
  const positions = new Float32Array(n * 3)
  const normals = new Float32Array(n * 3)
  const p = new Float64Array(3)
  const d = new Float64Array(3)
  for (let i = 0; i < n; i++) {
    rigidApply(rigid, points.positions[i * 3], points.positions[i * 3 + 1], points.positions[i * 3 + 2], p)
    positions[i * 3] = p[0]
    positions[i * 3 + 1] = p[1]
    positions[i * 3 + 2] = p[2]
    rigidRotate(rigid, points.normals[i * 3], points.normals[i * 3 + 1], points.normals[i * 3 + 2], d)
    normals[i * 3] = d[0]
    normals[i * 3 + 1] = d[1]
    normals[i * 3 + 2] = d[2]
  }
  return { positions, normals }
}

/** Point-to-point ICP: each pass is Horn's fit of a sample of moving
 *  points onto their nearest neighbours in the cloud that stays. */
export function refineIcp(
  moving: Float32Array,
  target: Float32Array,
  start: Rigid,
  reach: number,
  passes = 15,
): { rigid: Rigid; rms: number } {
  let rigid = start
  const grid = buildPointGrid(target, target.length / 3, Math.max(reach, 1e-6))
  const n = moving.length / 3
  const step = Math.max(1, Math.floor(n / 4000))
  let rms = Infinity
  const posed = new Float64Array(3)
  for (let pass = 0; pass < passes; pass++) {
    const src: Vec3[] = []
    const dst: Vec3[] = []
    for (let i = 0; i < n; i += step) {
      rigidApply(rigid, moving[i * 3], moving[i * 3 + 1], moving[i * 3 + 2], posed)
      const hit = nearestOn(grid, target, posed[0], posed[1], posed[2], reach)
      if (hit < 0) continue
      src.push([moving[i * 3], moving[i * 3 + 1], moving[i * 3 + 2]])
      dst.push([target[hit * 3], target[hit * 3 + 1], target[hit * 3 + 2]])
    }
    if (src.length < 12) break
    const fit = absoluteOrientation(src, dst)
    if (!fit) break
    rigid = fit.transform
    if (Math.abs(rms - fit.rms) < reach * 0.01) {
      rms = fit.rms
      break
    }
    rms = fit.rms
  }
  return { rigid, rms }
}

/** A coarse pose from the two clouds' principal frames, then ICP. */
export function autoAlignClouds(moving: Float32Array, target: Float32Array, reach: number): { rigid: Rigid; rms: number } {
  const from = frameOf(moving)
  const to = frameOf(target)
  const grid = buildPointGrid(target, target.length / 3, Math.max(reach, 1e-6))
  const signs: [number, number, number][] = [
    [1, 1, 1],
    [1, -1, -1],
    [-1, 1, -1],
    [-1, -1, 1],
  ]
  let best = identityRigid()
  let bestRms = Infinity
  const scratch = new Float32Array(Math.min(moving.length, 2400))
  const step = Math.max(1, Math.floor(moving.length / 3 / 800))
  let w = 0
  for (let i = 0; i < moving.length / 3 && w + 3 <= scratch.length; i += step) {
    scratch[w++] = moving[i * 3]
    scratch[w++] = moving[i * 3 + 1]
    scratch[w++] = moving[i * 3 + 2]
  }
  const sample = scratch.subarray(0, w)
  for (const s of signs) {
    const rigid = rigidFromFrames(from, to, s)
    const posed = applyToCloud({ positions: sample, normals: new Float32Array(sample.length) }, rigid).positions
    const rms = sampleRms(posed, target, grid, reach * 4)
    if (rms < bestRms) {
      bestRms = rms
      best = rigid
    }
  }
  return refineIcp(moving, target, best, reach * 3)
}

/** Pairs of corresponding points, then an optional ICP on the whole clouds. */
export function alignFromPairs(
  movingPoints: Vec3[],
  targetPoints: Vec3[],
  moving: Float32Array | null,
  target: Float32Array | null,
  reach: number,
  refine: boolean,
): { rigid: Rigid; rms: number } | null {
  const fit = absoluteOrientation(movingPoints, targetPoints)
  if (!fit) return null
  if (!refine || !moving || !target) return { rigid: fit.transform, rms: fit.rms }
  return refineIcp(moving, target, fit.transform, reach * 3)
}

/** The moving cloud carried by `rigid`, then joined to the one that stays.
 *  `voxel` above zero keeps one point per cell where they overlap. */
export function mergeClouds(stay: CloudPoints, moving: CloudPoints, rigid: Rigid, voxel: number): CloudPoints {
  const posed = applyToCloud(moving, rigid)
  const n = stay.positions.length / 3 + posed.positions.length / 3
  const positions = new Float32Array(n * 3)
  const normals = new Float32Array(n * 3)
  positions.set(stay.positions)
  positions.set(posed.positions, stay.positions.length)
  normals.set(stay.normals)
  normals.set(posed.normals, stay.normals.length)
  if (!(voxel > 0)) return { positions, normals }
  return voxelDownsample(positions, normals, voxel)
}

export { rigidCompose }
