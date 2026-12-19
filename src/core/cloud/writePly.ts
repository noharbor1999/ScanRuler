// SPDX-License-Identifier: AGPL-3.0-only
// A binary little-endian PLY of a cloud edit, so the session can put it
// back as the scan — points only, or points and the triangles a
// reconstruction made. The same encoding the point-cloud export writes.

export function writeCloudPly(positions: Float32Array, normals: Float32Array | null, indices: Uint32Array | null): ArrayBuffer {
  const count = Math.floor(positions.length / 3)
  const faces = indices ? Math.floor(indices.length / 3) : 0
  const lines = [
    'ply',
    'format binary_little_endian 1.0',
    'comment ScanRuler point cloud', // i18n-ok: a comment written into the file
    `element vertex ${count}`,
    'property float x',
    'property float y',
    'property float z',
  ]
  if (normals) lines.push('property float nx', 'property float ny', 'property float nz')
  if (faces > 0) lines.push(`element face ${faces}`, 'property list uchar int vertex_indices')
  lines.push('end_header')
  const header = new TextEncoder().encode(lines.join('\n') + '\n')
  const stride = normals ? 24 : 12
  const body = count * stride + (faces > 0 ? faces * (1 + 12) : 0)
  const buffer = new ArrayBuffer(header.length + body)
  new Uint8Array(buffer).set(header)
  const view = new DataView(buffer)
  let at = header.length
  for (let i = 0; i < count; i++) {
    const j = i * 3
    view.setFloat32(at, positions[j], true)
    view.setFloat32(at + 4, positions[j + 1], true)
    view.setFloat32(at + 8, positions[j + 2], true)
    if (normals) {
      view.setFloat32(at + 12, normals[j], true)
      view.setFloat32(at + 16, normals[j + 1], true)
      view.setFloat32(at + 20, normals[j + 2], true)
    }
    at += stride
  }
  if (indices && faces > 0) {
    for (let t = 0; t < faces; t++) {
      view.setUint8(at, 3)
      view.setInt32(at + 1, indices[t * 3], true)
      view.setInt32(at + 5, indices[t * 3 + 1], true)
      view.setInt32(at + 9, indices[t * 3 + 2], true)
      at += 13
    }
  }
  return buffer
}
