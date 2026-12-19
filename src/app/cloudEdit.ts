// SPDX-License-Identifier: AGPL-3.0-only
// Point-cloud edits as the panel and the commands run them: the worker
// computes the new points, and the session swaps the scan for a PLY of
// them — the same path an edit of the mesh takes, so undo puts the cloud
// back. Another cloud opened beside it is aligned and joined the same way.

import { commandHost, sceneOf } from '../commands/host'
import { CommandError } from '../commands/types'
import { alignFromPairs, autoAlignClouds, mergeClouds } from '../core/cloud/register'
import { writeCloudPly } from '../core/cloud/writePly'
import { cloudSpacing } from '../core/geometry/pointCloud'
import { fileScale, type MeshUnits } from '../core/meshUnits'
import type { Vec3 } from '../core/types'
import { MessageError, msg } from '../i18n'
import { useCloudParts, type CloudPart } from '../state/cloudPartsStore'
import { useStore } from '../state/store'

function session() {
  return commandHost().session
}

type CloudEdit = Parameters<NonNullable<ReturnType<typeof session>['clientRef']['current']>['cloudEdit']>[0]

async function swapBytes(bytes: ArrayBuffer, name: string): Promise<{ vertices: number; triangles: number }> {
  const store = useStore.getState()
  const stem = (store.fileName ?? 'cloud').replace(/\.[^.]+$/, '')
  await session().swap.swapScan(
    { name: `${stem}-${name}.ply`, file: new Blob([bytes]), units: 'mm' }, // units-ok: an edited cloud is written in millimetres
    store.appliedAlignment,
  )
  const after = useStore.getState()
  return { vertices: after.vertexCount, triangles: after.triangleCount }
}

/** Run a cloud edit and, when it returns points, make them the scan. */
export async function commitCloudEdit(label: string, edit: CloudEdit): Promise<{
  vertices: number
  removed: number
  triangles: number
  preview?: { removed: number; plane?: { nx: number; ny: number; nz: number; d: number } }
}> {
  const client = session().clientRef.current
  if (!client) throw new CommandError('unavailable', 'No scan is open.')
  if (useStore.getState().triangleCount > 0) throw new MessageError(msg('worker.needCloud'))
  const result = await client.cloudEdit(edit)
  if (!result.positions) {
    return { vertices: result.kept, removed: result.removed, triangles: 0, preview: { removed: result.removed, plane: result.plane } }
  }
  const bytes = writeCloudPly(result.positions, result.normals ?? null, result.indices ?? null)
  const swapped = await swapBytes(bytes, label)
  return { vertices: swapped.vertices, removed: result.removed, triangles: result.indices ? result.indices.length / 3 : swapped.triangles }
}

export const previewTable = (margin: number) => commitCloudEdit('table', { op: 'table', margin, apply: false })
export const applyTable = (margin: number) => commitCloudEdit('table', { op: 'table', margin, apply: true })
export const applyOutliers = (sigma: number, minCluster: number) => commitCloudEdit('outliers', { op: 'outliers', sigma, minCluster })
export const applyVoxel = (size: number) => commitCloudEdit('voxel', { op: 'voxel', size })
export const applyNormals = () => commitCloudEdit('normals', { op: 'normals' })
export const applyMesh = () => commitCloudEdit('mesh', { op: 'mesh' })

export async function selectLargest(): Promise<number> {
  const client = session().clientRef.current
  if (!client) throw new CommandError('unavailable', 'No scan is open.')
  const result = await client.cloudEdit({ op: 'select', mode: 'largest' })
  const scene = sceneOf()
  if (scene && result.vertices) scene.setPaintedVertices(result.vertices, '#e08a3c')
  return result.vertices?.length ?? 0
}

export async function selectConnected(): Promise<number> {
  const scene = sceneOf()
  const painted = scene?.paintedVertices() ?? new Uint32Array(0)
  if (painted.length === 0) throw new MessageError(msg('cloud.select.none'))
  const client = session().clientRef.current
  if (!client) throw new CommandError('unavailable', 'No scan is open.')
  const result = await client.cloudEdit({ op: 'select', mode: 'connected', vertices: painted.slice() })
  if (scene && result.vertices) scene.setPaintedVertices(result.vertices, '#e08a3c')
  return result.vertices?.length ?? 0
}

export function invertCloudSelection(): void {
  const scene = sceneOf()
  if (!scene) throw new CommandError('unavailable', 'Selecting points needs the viewport.')
  scene.invertPaint()
}

export async function deleteSelection(keep: boolean): Promise<{ vertices: number; removed: number }> {
  const scene = sceneOf()
  const painted = scene?.paintedVertices()
  if (!painted || painted.length === 0) throw new MessageError(msg('cloud.select.none'))
  const result = await commitCloudEdit(keep ? 'keep' : 'delete', { op: 'filter', vertices: painted.slice(), keep })
  return { vertices: result.vertices, removed: result.removed }
}

export async function openCloudPart(file: File, units: MeshUnits = 'mm'): Promise<CloudPart> {
  const client = session().clientRef.current
  if (!client) throw new CommandError('unavailable', 'No scan is open.')
  const buffer = await file.arrayBuffer()
  const { id, mesh } = await client.prepareScan(
    file.name,
    buffer,
    { mode: 'off', angleDeg: 30 },
    undefined,
    units,
    undefined,
    fileScale(file.name, units),
  )
  try {
    if (mesh.triangleCount > 0) throw new MessageError(msg('worker.needCloud'))
    const stored = useCloudParts.getState().add({
      name: file.name,
      positions: mesh.positions.slice(0, mesh.vertexCount * 3),
      normals: mesh.normals.slice(0, mesh.vertexCount * 3),
    })
    sceneOf()?.setExtraClouds(useCloudParts.getState().parts)
    return useCloudParts.getState().parts.find((p) => p.id === stored)!
  } finally {
    await client.discardImport([id])
  }
}

function activePart(): CloudPart {
  const s = useCloudParts.getState()
  const part = s.parts.find((p) => p.id === s.active) ?? s.parts[0]
  if (!part) throw new MessageError(msg('cloud.part.none'))
  return part
}

export async function mergeActive(opts: { pairs?: { scan: Vec3; part: Vec3 }[]; refine: boolean; voxel: number }) {
  const part = activePart()
  const client = session().clientRef.current
  if (!client) throw new CommandError('unavailable', 'No scan is open.')
  const scan = await client.cloudEdit({ op: 'copy' })
  if (!scan.positions || !scan.normals) throw new CommandError('failed', 'The scan could not be read.')
  const reach = Math.max(cloudSpacing(scan.positions, scan.positions.length / 3) * 4, 0.5)
  const aligned = opts.pairs && opts.pairs.length >= 3
    ? alignFromPairs(
        opts.pairs.map((p) => p.part),
        opts.pairs.map((p) => p.scan),
        part.positions,
        scan.positions,
        reach,
        opts.refine,
      )
    : autoAlignClouds(part.positions, scan.positions, reach)
  if (!aligned) throw new MessageError(msg('cloud.pairs.few'))
  const merged = mergeClouds(
    { positions: scan.positions, normals: scan.normals },
    part,
    aligned.rigid,
    opts.voxel,
  )
  const bytes = writeCloudPly(merged.positions, merged.normals, null)
  const swapped = await swapBytes(bytes, 'merged')
  useCloudParts.getState().remove(part.id)
  sceneOf()?.setExtraClouds(useCloudParts.getState().parts)
  return { vertices: swapped.vertices, triangles: swapped.triangles, rms: aligned.rms }
}

export function cloudVoxelHint(): number {
  const positions = sceneOf()?.scanPositions()
  if (!positions) return 1
  return Math.max(cloudSpacing(positions, positions.length / 3) * 2, 0.5)
}
