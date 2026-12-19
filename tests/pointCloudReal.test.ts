// SPDX-License-Identifier: AGPL-3.0-only
// Optional acceptance checks against real raw point clouds. The files are
// not in the repository. Set SCANRULER_POINTCLOUD_FIXTURES_DIR to a directory
// that holds them under these names, or the tests are skipped:
//   drill.ply, drill.xyz, bunny.ply, milk.ply, milk.xyz

import { existsSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { describe, expect, it } from 'vitest'
import { parsePLY } from '../src/core/parsers/ply'
import { parseXYZ } from '../src/core/parsers/xyz'
import { buildMeshGraph } from '../src/core/geometry/buildGraph'
import { extentOf } from '../src/core/geometry/bounds'
import { fitPlaneFromSeed } from '../src/core/fit/fitPlaneFromSeed'
import { isPointCloud } from '../src/core/types'

const SETTINGS = { method: 'gaussian', sigma: 3 } as const

const DIR = process.env.SCANRULER_POINTCLOUD_FIXTURES_DIR

function fixture(name: string): string | null {
  if (!DIR) return null
  const path = join(DIR, name)
  return existsSync(path) ? path : null
}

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

describe.skipIf(!DIR)('real raw point clouds', () => {
  const drillPly = fixture('drill.ply')
  const drillXyz = fixture('drill.xyz')
  const bunny = fixture('bunny.ply')
  const milkPly = fixture('milk.ply')
  const milkXyz = fixture('milk.xyz')

  it.skipIf(!drillPly)('loads the drill PLY', () => {
    const { graph } = load(drillPly!)
    expect(graph.vertexCount).toBe(50643)
    const { min, max } = extentOf(graph.positions)
    expect(max[0] - min[0]).toBeGreaterThan(10)
    expect(max[1] - min[1]).toBeGreaterThan(10)
    const fit = fitPlaneFromSeed(graph, [100], SETTINGS)
    expect(fit.usedPoints).toBeGreaterThan(20)
    expect(fit.sigma).toBeLessThan(1)
  })

  it.skipIf(!drillXyz)('loads the drill XYZ', () => {
    const { graph } = load(drillXyz!)
    expect(graph.vertexCount).toBe(50643)
  })

  it.skipIf(!bunny)('loads the bunny PLY', () => {
    const { graph } = load(bunny!)
    expect(graph.vertexCount).toBe(362272)
    const { min, max } = extentOf(graph.positions)
    expect(max[1] - min[1]).toBeGreaterThan(50)
    const fit = fitPlaneFromSeed(graph, [1000], SETTINGS)
    expect(fit.usedPoints).toBeGreaterThan(20)
  }, 60_000)

  it.skipIf(!milkPly)('loads the milk carton PLY and fits a plane', () => {
    const { graph } = load(milkPly!)
    expect(graph.vertexCount).toBe(12575)
    const fit = fitPlaneFromSeed(graph, [50], SETTINGS)
    expect(fit.usedPoints).toBeGreaterThan(20)
    expect(fit.sigma).toBeLessThan(5)
  })

  it.skipIf(!milkXyz)('loads the milk carton XYZ', () => {
    const { graph } = load(milkXyz!)
    expect(graph.vertexCount).toBe(12575)
  })
})
