// SPDX-License-Identifier: AGPL-3.0-only
// Real raw point clouds, kept out of the repo the way the ball bar is.
// Looked for under the uploads the task was given, and skipped when they
// are not there.
import { existsSync, readFileSync } from 'node:fs'
import { describe, expect, it } from 'vitest'
import { parsePLY } from '../src/core/parsers/ply'
import { parseXYZ } from '../src/core/parsers/xyz'
import { buildMeshGraph } from '../src/core/geometry/buildGraph'
import { extentOf } from '../src/core/geometry/bounds'
import { fitPlaneFromSeed } from '../src/core/fit/fitPlaneFromSeed'
import { isPointCloud } from '../src/core/types'

const SETTINGS = { method: 'gaussian', sigma: 3 } as const

const FILES = {
  drillPly: '/home/ubuntu/.cursor/projects/workspace/uploads/01_stanford_drill_1.6mm_raw_pointcloud_d5f7.ply',
  drillXyz: '/home/ubuntu/.cursor/projects/workspace/uploads/01_stanford_drill_1.6mm_raw_pointcloud_e0eb.xyz',
  bunny: '/home/ubuntu/.cursor/projects/workspace/uploads/02_stanford_bunny_raw_pointcloud_634f.ply',
  milkPly: '/home/ubuntu/.cursor/projects/workspace/uploads/03_pcl_milk_carton_raw_pointcloud_eb44.ply',
  milkXyz: '/home/ubuntu/.cursor/projects/workspace/uploads/03_pcl_milk_carton_raw_pointcloud_5c8c.xyz',
}

const have = (path: string) => existsSync(path)
const bytes = (path: string) => {
  const buf = readFileSync(path)
  return buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength)
}

function load(path: string) {
  const buffer = bytes(path)
  const parsed = path.endsWith('.ply') ? parsePLY(buffer) : parseXYZ(buffer)
  expect(parsed.kind).toBe('cloud')
  const graph = buildMeshGraph(parsed)
  expect(isPointCloud(graph)).toBe(true)
  return { parsed, graph }
}

describe('real raw point clouds', () => {
  it.skipIf(!have(FILES.drillPly))('loads the Stanford drill PLY', () => {
    const { graph } = load(FILES.drillPly)
    expect(graph.vertexCount).toBe(50643)
    const { min, max } = extentOf(graph.positions)
    expect(max[0] - min[0]).toBeGreaterThan(10)
    expect(max[1] - min[1]).toBeGreaterThan(10)
    const fit = fitPlaneFromSeed(graph, [100], SETTINGS)
    expect(fit.usedPoints).toBeGreaterThan(20)
    expect(fit.sigma).toBeLessThan(1)
  })

  it.skipIf(!have(FILES.drillXyz))('loads the Stanford drill XYZ', () => {
    const { graph } = load(FILES.drillXyz)
    expect(graph.vertexCount).toBe(50643)
  })

  it.skipIf(!have(FILES.bunny))('loads the Stanford bunny', () => {
    const { graph } = load(FILES.bunny)
    expect(graph.vertexCount).toBe(362272)
    const { min, max } = extentOf(graph.positions)
    expect(max[1] - min[1]).toBeGreaterThan(50)
    const fit = fitPlaneFromSeed(graph, [1000], SETTINGS)
    expect(fit.usedPoints).toBeGreaterThan(20)
  }, 60_000)

  it.skipIf(!have(FILES.milkPly))('loads the milk carton PLY and fits a plane', () => {
    const { graph } = load(FILES.milkPly)
    expect(graph.vertexCount).toBe(12575)
    const fit = fitPlaneFromSeed(graph, [50], SETTINGS)
    expect(fit.usedPoints).toBeGreaterThan(20)
    expect(fit.sigma).toBeLessThan(5)
  })

  it.skipIf(!have(FILES.milkXyz))('loads the milk carton XYZ', () => {
    const { graph } = load(FILES.milkXyz)
    expect(graph.vertexCount).toBe(12575)
  })
})
