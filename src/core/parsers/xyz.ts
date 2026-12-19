// SPDX-License-Identifier: AGPL-3.0-only
// ASCII point clouds: one point a line, whitespace or commas between the
// numbers. XYZ is the usual name; PTS is the same file, sometimes with a
// count on the first line. Comment and header lines — empty, or starting
// with # or // — are passed over.
//
// After x y z a line may carry a normal (nx ny nz), a colour (r g b), both,
// or a single intensity, which is passed over. A normal is told from a
// colour by its length: a scanner's normal is a unit vector, a colour is
// not. Colours written 0…1 are taken as such; 0…255 as bytes.

import { MessageError, msg, type Words } from '../../i18n'
import type { ParsedMesh } from '../types'
import { eachLine, gatherFloats } from './textChunks'

const COMMENT = /^\s*(#|\/\/|$)/

function numbersOf(line: string): number[] | null {
  const cleaned = line.replace(/,/g, ' ').trim()
  if (cleaned === '' || COMMENT.test(cleaned)) return null
  const parts = cleaned.split(/\s+/)
  const nums: number[] = []
  for (const p of parts) {
    const v = Number(p)
    if (!Number.isFinite(v)) return nums.length === 0 ? null : nums
    nums.push(v)
  }
  return nums.length >= 3 ? nums : null
}

/** A first line that is a single integer: a PTS count, not a point. */
function isCountLine(line: string): boolean {
  return /^\s*\d+\s*$/.test(line)
}

function looksLikeNormal(a: number, b: number, c: number): boolean {
  const len = Math.hypot(a, b, c)
  return len > 0.5 && len < 1.5 && (a < 0 || b < 0 || c < 0 || Math.max(a, b, c) <= 1.01)
}

function looksLikeColor(a: number, b: number, c: number): boolean {
  if (a < 0 || b < 0 || c < 0) return false
  if (a <= 1 && b <= 1 && c <= 1) return true
  return a <= 255 && b <= 255 && c <= 255 && (a > 1 || b > 1 || c > 1 || Number.isInteger(a) || Number.isInteger(b) || Number.isInteger(c))
}

function colorByte(v: number, unit: boolean): number {
  const byte = unit ? v * 255 : v
  return Math.max(0, Math.min(255, Math.round(byte)))
}

export function parseXYZ(buffer: ArrayBuffer, onProgress?: (text: Words) => void): ParsedMesh {
  onProgress?.(msg('parse.progress.xyz'))
  const bytes = new Uint8Array(buffer)
  const positions = gatherFloats()
  const normals = gatherFloats()
  const colors = gatherFloats()
  let sawNormal = false
  let sawColor = false
  let colorUnit = true
  let lines = 0
  let first = true

  eachLine(bytes, (line) => {
    lines++
    if (first && isCountLine(line)) {
      first = false
      return
    }
    first = false
    const nums = numbersOf(line)
    if (!nums) return
    positions.push3(nums[0], nums[1], nums[2])
    const rest = nums.length - 3
    if (rest >= 6 && looksLikeNormal(nums[3], nums[4], nums[5]) && looksLikeColor(nums[6], nums[7], nums[8])) {
      normals.push3(nums[3], nums[4], nums[5])
      colors.push3(nums[6], nums[7], nums[8])
      sawNormal = true
      sawColor = true
      if (nums[6] > 1 || nums[7] > 1 || nums[8] > 1) colorUnit = false
    } else if (rest >= 6 && looksLikeColor(nums[3], nums[4], nums[5]) && looksLikeNormal(nums[6], nums[7], nums[8])) {
      colors.push3(nums[3], nums[4], nums[5])
      normals.push3(nums[6], nums[7], nums[8])
      sawNormal = true
      sawColor = true
      if (nums[3] > 1 || nums[4] > 1 || nums[5] > 1) colorUnit = false
    } else if (rest >= 3 && looksLikeNormal(nums[3], nums[4], nums[5])) {
      normals.push3(nums[3], nums[4], nums[5])
      sawNormal = true
    } else if (rest >= 3 && looksLikeColor(nums[3], nums[4], nums[5])) {
      colors.push3(nums[3], nums[4], nums[5])
      sawColor = true
      if (nums[3] > 1 || nums[4] > 1 || nums[5] > 1) colorUnit = false
    } else {
      // Keep the arrays in step: a line without a normal or a colour still
      // occupies a slot, filled when the cloud is finished.
      if (sawNormal) normals.push3(0, 0, 0)
      if (sawColor) colors.push3(0, 0, 0)
    }
    if (onProgress && ((positions.length / 3) & 0xfffff) === 0 && positions.length > 3) {
      onProgress(msg('parse.progress.xyz.percent', { percent: Math.min(99, Math.round((lines / Math.max(lines, 1)) * 100)) }))
    }
  }, (done) => onProgress?.(msg('parse.progress.xyz.percent', { percent: Math.round(done * 100) })))

  const xyz = positions.take()
  if (xyz.length < 9) throw new MessageError(msg('parse.xyz.noPoints'))
  const count = xyz.length / 3
  const mesh: ParsedMesh = { kind: 'cloud', positions: xyz }
  if (sawNormal) {
    const n = normals.take()
    if (n.length === count * 3) mesh.normals = n
  }
  if (sawColor) {
    const c = colors.take()
    if (c.length === count * 3) {
      const rgb = new Uint8Array(count * 3)
      let varied = false
      for (let i = 0; i < rgb.length; i++) {
        rgb[i] = colorByte(c[i], colorUnit)
        if (i >= 3 && rgb[i] !== rgb[i % 3]) varied = true
      }
      if (varied) mesh.colors = rgb
    }
  }
  return mesh
}

/** Whether the bytes look like an ASCII point cloud rather than a mesh of
 *  another format that happens to use the same extension. */
export function looksLikeXyz(buffer: ArrayBuffer): boolean {
  const bytes = new Uint8Array(buffer)
  const n = Math.min(bytes.length, 4096)
  let text = 0
  for (let i = 0; i < n; i++) {
    const b = bytes[i]
    if (b === 9 || b === 10 || b === 13 || (b >= 32 && b < 127)) text++
  }
  return n > 0 && text / n > 0.9
}
