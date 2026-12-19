// SPDX-License-Identifier: AGPL-3.0-only
// Drawing and picking a raw point cloud in the viewport. The scan is a
// THREE.Points rather than a mesh: there are no triangles to shade or to
// raycast. Each point is lit by its normal, wears the same colour, tint and
// marking a mesh vertex does, and is picked as the point nearest the ray.

import * as THREE from 'three'
import { buildPointGrid, nearestPointToRay, type PointGrid } from '../core/geometry/pointCloud'
import type { ViewTheme } from './viewThemes'

const VERT = /* glsl */ `
attribute vec3 color;
attribute float paint;
attribute float tint;
uniform float uSize;
uniform vec3 uPaintColor;
uniform float uSurfaceOwn;
varying vec3 vColor;
varying vec3 vNormal;
varying float vPaint;
void main() {
  vNormal = normalize(normalMatrix * normal);
  vPaint = paint;
  vec3 base = color / 255.0;
  vColor = paint > 0.5 ? uPaintColor : base;
  vec4 mv = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mv;
  gl_PointSize = uSize * (300.0 / max(-mv.z, 0.001));
}
`

const FRAG = /* glsl */ `
varying vec3 vColor;
varying vec3 vNormal;
varying float vPaint;
void main() {
  vec2 p = gl_PointCoord * 2.0 - 1.0;
  if (dot(p, p) > 1.0) discard;
  vec3 n = normalize(vNormal);
  float ndl = abs(n.z);
  float lit = 0.28 + 0.72 * ndl;
  gl_FragColor = vec4(vColor * lit, 1.0);
}
`

export function isCloudObject(obj: THREE.Object3D | null | undefined): obj is THREE.Points {
  return obj instanceof THREE.Points
}

export function cloudPointSize(radius: number, vertexCount: number): number {
  const spacing = (2 * radius) / Math.max(Math.cbrt(vertexCount), 1)
  return Math.max(spacing * 1.6, radius * 0.004, 1e-4)
}

export function makeCloudMaterial(theme: ViewTheme, size: number, paintColor: THREE.Color): THREE.ShaderMaterial {
  void theme
  return new THREE.ShaderMaterial({
    uniforms: {
      uSize: { value: size },
      uPaintColor: { value: paintColor },
      uSurfaceOwn: { value: 0 },
    },
    vertexShader: VERT,
    fragmentShader: FRAG,
    transparent: false,
    depthWrite: true,
  })
}

const grids = new WeakMap<THREE.BufferGeometry, PointGrid>()

export function cloudGridOf(geometry: THREE.BufferGeometry): PointGrid {
  const held = grids.get(geometry)
  if (held) return held
  const pos = (geometry.getAttribute('position') as THREE.BufferAttribute).array as Float32Array
  const n = pos.length / 3
  const box = geometry.boundingBox
  const diag = box ? box.min.distanceTo(box.max) : 1
  const cell = Math.max(diag / Math.max(Math.cbrt(n), 1), 1e-6)
  const grid = buildPointGrid(pos, n, cell)
  grids.set(geometry, grid)
  return grid
}

export function forgetCloudGrid(geometry: THREE.BufferGeometry): void {
  grids.delete(geometry)
}

/** The cloud point nearest the ray, as a three.js intersection. */
export function pickCloud(
  points: THREE.Points,
  raycaster: THREE.Raycaster,
  reach: number,
): THREE.Intersection | null {
  const geometry = points.geometry as THREE.BufferGeometry
  const pos = (geometry.getAttribute('position') as THREE.BufferAttribute).array as Float32Array
  const n = pos.length / 3
  points.updateWorldMatrix(true, false)
  const inv = new THREE.Matrix4().copy(points.matrixWorld).invert()
  const origin = raycaster.ray.origin.clone().applyMatrix4(inv)
  const dir = raycaster.ray.direction.clone().transformDirection(inv)
  const hit = nearestPointToRay(
    pos,
    n,
    cloudGridOf(geometry),
    [origin.x, origin.y, origin.z],
    [dir.x, dir.y, dir.z],
    reach,
  )
  if (!hit) return null
  const local = new THREE.Vector3(pos[hit.vertex * 3], pos[hit.vertex * 3 + 1], pos[hit.vertex * 3 + 2])
  const world = local.clone().applyMatrix4(points.matrixWorld)
  return {
    distance: raycaster.ray.origin.distanceTo(world),
    point: world,
    object: points,
    index: hit.vertex,
    faceIndex: hit.vertex,
  }
}

/** Install a raycast that finds the nearest point, so hover, click and the
 *  brush all land on the cloud the way they land on a mesh. */
export function armCloudRaycast(points: THREE.Points, reach: () => number): void {
  points.raycast = (raycaster, intersects) => {
    const hit = pickCloud(points, raycaster, reach())
    if (hit) intersects.push(hit)
  }
}
