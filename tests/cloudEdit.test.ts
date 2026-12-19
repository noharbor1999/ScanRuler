// SPDX-License-Identifier: AGPL-3.0-only
import { describe, expect, it } from 'vitest'
import { buildMeshGraph } from '../src/core/geometry/buildGraph'
import {
  cloudComponents,
  filterCloud,
  findTable,
  largestComponent,
  maskOf,
  removeOutliers,
  removeTable,
  voxelDownsample,
} from '../src/core/cloud/edit'
import { alignFromPairs, autoAlignClouds, mergeClouds } from '../src/core/cloud/register'
import { meshFromCloud } from '../src/core/cloud/meshCloud'
import { writeCloudPly } from '../src/core/cloud/writePly'
import { parsePLY } from '../src/core/parsers/ply'
import { rigidFromAxisAngle } from '../src/core/deviation/rigid'
import { sampleSphere } from './helpers'

function grid(n: number, z: number, noise = 0): Float32Array {
  const out = new Float32Array(n * n * 3)
  let w = 0
  for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
    out[w++] = i
    out[w++] = j
    out[w++] = z + (noise ? ((i * 3 + j) % 5) * noise : 0)
  }
  return out
}

function cloud(positions: Float32Array, normals?: Float32Array) {
  const n = new Float32Array(positions.length)
  if (normals) n.set(normals)
  else for (let i = 2; i < n.length; i += 3) n[i] = 1
  return buildMeshGraph({ kind: 'cloud', positions, normals: n })
}

describe('point cloud cleanup', () => {
  it('downsamples a grid to one point per voxel', () => {
    const g = cloud(grid(10, 0))
    const thin = voxelDownsample(g.positions, g.normals, 2)
    expect(thin.positions.length / 3).toBeLessThan(g.vertexCount / 2)
    expect(thin.positions.length / 3).toBeGreaterThan(10)
  })

  it('drops a lone speck far from the object', () => {
    const base = grid(8, 0)
    const positions = new Float32Array(base.length + 3)
    positions.set(base)
    positions[base.length] = 100
    positions[base.length + 1] = 100
    positions[base.length + 2] = 100
    const g = cloud(positions)
    const cut = removeOutliers(g, 1, 4)
    expect(cut.removed).toBeGreaterThan(0)
    expect(cut.points.positions.length / 3).toBeLessThan(g.vertexCount)
  })

  it('finds a table under a raised patch and can remove it', () => {
    const table = grid(12, 0)
    const object = grid(6, 8)
    const positions = new Float32Array(table.length + object.length)
    positions.set(table)
    // Shift the object sideways so it is not the same columns.
    for (let i = 0; i < object.length; i += 3) object[i] += 20
    positions.set(object, table.length)
    const g = cloud(positions)
    const found = findTable(g, 1)
    expect(found).not.toBeNull()
    expect(found!.count).toBeGreaterThan(20)
    const cut = removeTable(g, 1)
    expect(cut).not.toBeNull()
    expect(cut!.removed).toBeGreaterThan(20)
    expect(cut!.points.positions.length / 3).toBeLessThan(g.vertexCount)
  })

  it('names the largest piece, and the piece a point belongs to', () => {
    const a = grid(6, 0)
    const b = grid(3, 0)
    for (let i = 0; i < b.length; i += 3) b[i] += 40
    const positions = new Float32Array(a.length + b.length)
    positions.set(a)
    positions.set(b, a.length)
    const g = cloud(positions)
    const parts = cloudComponents(g)
    expect(parts.length).toBeGreaterThanOrEqual(2)
    const main = largestComponent(g)
    expect(main.length).toBe(parts[0].length)
    expect(main.length).toBeGreaterThan(parts[1].length)
    const grown = cloudComponents(g)
    expect(grown[0].length).toBe(main.length)
  })

  it('keeps only the named points, or drops them', () => {
    const g = cloud(grid(4, 0))
    const keep = maskOf(g.vertexCount, [0, 1, 2], true)
    expect(filterCloud(g.positions, g.normals, keep).positions.length / 3).toBe(3)
    const drop = maskOf(g.vertexCount, [0, 1, 2], false)
    expect(filterCloud(g.positions, g.normals, drop).positions.length / 3).toBe(g.vertexCount - 3)
  })
})

describe('aligning and merging two clouds', () => {
  it('recovers a known rotation from three pairs', () => {
    const rigid = rigidFromAxisAngle([0, 0, 1], Math.PI / 2)
    const src: [number, number, number][] = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
    const dst = src.map((p) => {
      const x = rigid.r[0] * p[0] + rigid.r[1] * p[1] + rigid.r[2] * p[2] + rigid.t[0]
      const y = rigid.r[3] * p[0] + rigid.r[4] * p[1] + rigid.r[5] * p[2] + rigid.t[1]
      const z = rigid.r[6] * p[0] + rigid.r[7] * p[1] + rigid.r[8] * p[2] + rigid.t[2]
      return [x, y, z] as [number, number, number]
    })
    const fit = alignFromPairs(src, dst, null, null, 1, false)
    expect(fit).not.toBeNull()
    expect(fit!.rms).toBeLessThan(1e-6)
  })

  it('merges a shifted copy back onto the original', () => {
    const positions = grid(8, 0)
    const normals = new Float32Array(positions.length)
    for (let i = 2; i < normals.length; i += 3) normals[i] = 1
    const shifted = new Float32Array(positions)
    for (let i = 0; i < shifted.length; i += 3) shifted[i] += 3
    const fit = autoAlignClouds(shifted, positions, 2)
    const merged = mergeClouds({ positions, normals }, { positions: shifted, normals }, fit.rigid, 1.5)
    expect(merged.positions.length / 3).toBeLessThan(positions.length / 3 * 2)
    expect(fit.rms).toBeLessThan(2)
  })
})

describe('a mesh from a point cloud', () => {
  it('covers a sampled sphere with triangles that round-trip as a PLY mesh', () => {
    const positions = sampleSphere(400, [0, 0, 0], 5, 0)
    const g = buildMeshGraph({ kind: 'cloud', positions })
    const mesh = meshFromCloud(g, 3)
    expect(mesh.indices.length).toBeGreaterThan(30)
    const bytes = writeCloudPly(mesh.positions, mesh.normals, mesh.indices)
    const read = parsePLY(bytes)
    expect(read.kind).toBe('indexed')
    expect(read.indices!.length).toBe(mesh.indices.length)
  })
})
