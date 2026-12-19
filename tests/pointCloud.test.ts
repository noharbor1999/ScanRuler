// SPDX-License-Identifier: AGPL-3.0-only
import { describe, expect, it } from 'vitest'
import { parsePLY } from '../src/core/parsers/ply'
import { parseXYZ } from '../src/core/parsers/xyz'
import { buildMeshGraph } from '../src/core/geometry/buildGraph'
import { isPointCloud } from '../src/core/types'
import { fitPlaneFromSeed } from '../src/core/fit/fitPlaneFromSeed'
import { fitSphereFromSeed } from '../src/core/fit/fitSphereFromSeed'
import { fitCylinderFromSeed } from '../src/core/fit/fitCylinderFromSeed'
import { fitPlaneOnSelection } from '../src/core/fit/fitPlaneFromSeed'
import { sliceMesh } from '../src/core/section/slice'
import { scanSpot } from '../src/core/geometry/nearest'
import { extentOf } from '../src/core/geometry/bounds'
import { sampleSphere } from './helpers'

const SETTINGS = { method: 'gaussian', sigma: 3 } as const

function asciiCloudPly(points: string, extra: string[] = []): ArrayBuffer {
  const n = points.trim().split('\n').length
  const text = ['ply', 'format ascii 1.0', `element vertex ${n}`, 'property float x', 'property float y', 'property float z', ...extra, 'end_header', points, ''].join('\n')
  return new TextEncoder().encode(text).buffer as ArrayBuffer
}

function binaryCloudPly(little: boolean, verts: number[][], extras?: { normals?: number[][]; colors?: number[][] }): ArrayBuffer {
  const n = verts.length
  const props = ['property float x', 'property float y', 'property float z']
  if (extras?.normals) props.push('property float nx', 'property float ny', 'property float nz')
  if (extras?.colors) props.push('property uchar red', 'property uchar green', 'property uchar blue')
  const header = new TextEncoder().encode(['ply', `format binary_${little ? 'little' : 'big'}_endian 1.0`, `element vertex ${n}`, ...props, 'end_header', ''].join('\n'))
  const stride = 12 + (extras?.normals ? 12 : 0) + (extras?.colors ? 3 : 0)
  const body = new ArrayBuffer(n * stride)
  const dv = new DataView(body)
  for (let i = 0; i < n; i++) {
    let at = i * stride
    dv.setFloat32(at, verts[i][0], little)
    dv.setFloat32(at + 4, verts[i][1], little)
    dv.setFloat32(at + 8, verts[i][2], little)
    at += 12
    if (extras?.normals) {
      dv.setFloat32(at, extras.normals[i][0], little)
      dv.setFloat32(at + 4, extras.normals[i][1], little)
      dv.setFloat32(at + 8, extras.normals[i][2], little)
      at += 12
    }
    if (extras?.colors) {
      dv.setUint8(at, extras.colors[i][0])
      dv.setUint8(at + 1, extras.colors[i][1])
      dv.setUint8(at + 2, extras.colors[i][2])
    }
  }
  const out = new Uint8Array(header.length + body.byteLength)
  out.set(header, 0)
  out.set(new Uint8Array(body), header.length)
  return out.buffer
}

function planeCloud(n = 20, z = 5): Float32Array {
  const out = new Float32Array(n * n * 3)
  let w = 0
  for (let i = 0; i < n; i++) {
    for (let j = 0; j < n; j++) {
      out[w++] = i
      out[w++] = j
      out[w++] = z
    }
  }
  return out
}

function cylinderCloud(radius = 5, height = 20, rings = 24, around = 32): Float32Array {
  const out = new Float32Array(rings * around * 3)
  let w = 0
  for (let i = 0; i < rings; i++) {
    const z = (i / (rings - 1) - 0.5) * height
    for (let k = 0; k < around; k++) {
      const a = (k / around) * Math.PI * 2
      out[w++] = radius * Math.cos(a)
      out[w++] = radius * Math.sin(a)
      out[w++] = z
    }
  }
  return out
}

describe('face-less PLY', () => {
  it('reads an ASCII cloud of x y z', () => {
    const mesh = parsePLY(asciiCloudPly('0 0 0\n1 0 0\n0 1 0\n'))
    expect(mesh.kind).toBe('cloud')
    expect(Array.from(mesh.positions)).toEqual([0, 0, 0, 1, 0, 0, 0, 1, 0])
    expect(mesh.indices).toBeUndefined()
  })

  it('reads colours and normals from an ASCII cloud', () => {
    const mesh = parsePLY(asciiCloudPly(
      '0 0 0 0 0 1 255 0 0\n1 0 0 0 0 1 0 255 0\n0 1 0 0 0 1 0 0 255\n',
      ['property float nx', 'property float ny', 'property float nz', 'property uchar red', 'property uchar green', 'property uchar blue'],
    ))
    expect(mesh.kind).toBe('cloud')
    expect(Array.from(mesh.normals!)).toEqual([0, 0, 1, 0, 0, 1, 0, 0, 1])
    expect(Array.from(mesh.colors!)).toEqual([255, 0, 0, 0, 255, 0, 0, 0, 255])
  })

  it('reads a binary little-endian cloud, and a big-endian one', () => {
    const verts = [[0, 0, 0], [2, 0, 0], [0, 3, 0]]
    for (const little of [true, false]) {
      const mesh = parsePLY(binaryCloudPly(little, verts, { normals: [[0, 0, 1], [0, 0, 1], [0, 0, 1]] }))
      expect(mesh.kind).toBe('cloud')
      expect(Array.from(mesh.positions)).toEqual([0, 0, 0, 2, 0, 0, 0, 3, 0])
      expect(mesh.normals![2]).toBeCloseTo(1)
    }
  })

  it('still reads a PLY that has faces as a mesh', () => {
    const text = ['ply', 'format ascii 1.0', 'element vertex 3', 'property float x', 'property float y', 'property float z', 'element face 1', 'property list uchar int vertex_indices', 'end_header', '0 0 0', '1 0 0', '0 1 0', '3 0 1 2', ''].join('\n')
    const mesh = parsePLY(new TextEncoder().encode(text).buffer as ArrayBuffer)
    expect(mesh.kind).toBe('indexed')
    expect(Array.from(mesh.indices!)).toEqual([0, 1, 2])
  })
})

describe('XYZ and PTS', () => {
  const buf = (text: string) => new TextEncoder().encode(text).buffer as ArrayBuffer

  it('reads x y z, skipping comments and blank lines', () => {
    const mesh = parseXYZ(buf('# a scan\n\n1 2 3\n4, 5, 6\n// more\n7 8 9\n'))
    expect(mesh.kind).toBe('cloud')
    expect(Array.from(mesh.positions)).toEqual([1, 2, 3, 4, 5, 6, 7, 8, 9])
  })

  it('reads normals and colours, and a PTS count line', () => {
    const mesh = parseXYZ(buf('3\n0 0 0 0 0 1\n1 0 0 0 0 1\n0 1 0 0 0 1\n'))
    expect(mesh.positions.length).toBe(9)
    expect(mesh.normals![2]).toBeCloseTo(1)
    const coloured = parseXYZ(buf('0 0 0 255 0 0\n1 0 0 0 255 0\n0 1 0 0 0 255\n'))
    expect(Array.from(coloured.colors!)).toEqual([255, 0, 0, 0, 255, 0, 0, 0, 255])
  })

  it('refuses a file with fewer than three points', () => {
    expect(() => parseXYZ(buf('1 2 3\n4 5 6\n'))).toThrow(/no points/)
  })
})

describe('a point cloud as a graph', () => {
  it('builds neighbours and normals, with no triangles', () => {
    const g = buildMeshGraph({ kind: 'cloud', positions: planeCloud() })
    expect(isPointCloud(g)).toBe(true)
    expect(g.triangleCount).toBe(0)
    expect(g.vertexCount).toBe(400)
    expect(g.adjOffsets[g.vertexCount]).toBeGreaterThan(0)
    // A flat cloud's normals stand square to it.
    expect(Math.abs(g.normals[2])).toBeGreaterThan(0.9)
  })

  it('keeps the file\'s own normals', () => {
    const positions = planeCloud(8)
    const normals = new Float32Array(positions.length)
    for (let i = 0; i < positions.length; i += 3) normals[i + 2] = 1
    const g = buildMeshGraph({ kind: 'cloud', positions, normals })
    expect(g.normals[2]).toBeCloseTo(1)
  })

  it('names a vertex as its own seed', () => {
    const g = buildMeshGraph({ kind: 'cloud', positions: planeCloud(6) })
    const spot = scanSpot(g, { vertex: 3 })
    expect(spot.triangle).toEqual([3, 3, 3])
  })
})

describe('fitting a point cloud', () => {
  it('fits a plane from a click', () => {
    const g = buildMeshGraph({ kind: 'cloud', positions: planeCloud(16, 4) })
    const fit = fitPlaneFromSeed(g, [10], SETTINGS)
    expect(Math.abs(fit.normal[2])).toBeGreaterThan(0.99)
    expect(Math.abs(fit.center[2] - 4)).toBeLessThan(0.05)
    expect(fit.sigma).toBeLessThan(0.05)
  })

  it('fits a plane on a marked patch', () => {
    const g = buildMeshGraph({ kind: 'cloud', positions: planeCloud(16, 4) })
    const selection = Uint32Array.from({ length: g.vertexCount }, (_, i) => i)
    const fit = fitPlaneOnSelection(g, selection, SETTINGS)
    expect(Math.abs(fit.normal[2])).toBeGreaterThan(0.99)
  })

  it('fits a sphere from a click', () => {
    const g = buildMeshGraph({ kind: 'cloud', positions: sampleSphere(800, [0, 0, 0], 5, 0.01) })
    const fit = fitSphereFromSeed(g, [0], SETTINGS)
    expect(fit.radius).toBeGreaterThan(4.8)
    expect(fit.radius).toBeLessThan(5.2)
    expect(Math.hypot(fit.center[0], fit.center[1], fit.center[2])).toBeLessThan(0.15)
  })

  it('fits a cylinder from a click', () => {
    const g = buildMeshGraph({ kind: 'cloud', positions: cylinderCloud() })
    const fit = fitCylinderFromSeed(g, [0], SETTINGS)
    expect(fit.radius).toBeGreaterThan(4.7)
    expect(fit.radius).toBeLessThan(5.3)
    expect(Math.abs(fit.axis[2])).toBeGreaterThan(0.95)
  })
})

describe('a section through a point cloud', () => {
  it('cuts a plane of points into a chain on the plane', () => {
    const positions = planeCloud(12, 0)
    // Stand the plane up so a cut at z = 0 is not the whole cloud: a wall
    // of points in x = 0, cut by the YZ... cut by x = 0 through a box of points.
    const wall = new Float32Array(12 * 12 * 3)
    let w = 0
    for (let i = 0; i < 12; i++) {
      for (let j = 0; j < 12; j++) {
        wall[w++] = 0
        wall[w++] = i
        wall[w++] = j
      }
    }
    const cut = sliceMesh(wall, new Uint32Array(0), [0, 0, 0], [1, 0, 0])
    expect(cut.points.length).toBeGreaterThan(30)
    for (let i = 0; i < cut.points.length; i += 3) expect(Math.abs(cut.points[i])).toBeLessThan(1e-5)
    void positions
  })
})

describe('the bounding box of a parsed cloud', () => {
  it('covers every point', () => {
    const mesh = parseXYZ(new TextEncoder().encode('0 0 0\n10 0 0\n0 4 0\n0 0 2\n').buffer as ArrayBuffer)
    const { min, max } = extentOf(mesh.positions)
    expect(min).toEqual([0, 0, 0])
    expect(max).toEqual([10, 4, 2])
  })
})
