// SPDX-License-Identifier: AGPL-3.0-only
// Point-cloud cleanup, meshing and merging. The same functions the panel
// runs; an agent calls them by name. Lengths are millimetres.

import {
  applyMesh,
  applyNormals,
  applyOutliers,
  applyTable,
  applyVoxel,
  deleteSelection,
  invertCloudSelection,
  mergeActive,
  openCloudPart,
  previewTable,
  selectConnected,
  selectLargest,
} from '../../app/cloudEdit'
import { fileOf } from './common'
import { unitsSchema } from './scan'
import { useCloudParts } from '../../state/cloudPartsStore'
import { bool, bytes, num, obj, str, vec3 } from '../schema'
import type { Command } from '../types'
import type { MeshUnits } from '../../core/meshUnits'
import type { Vec3 } from '../../core/types'

const margin = num('How far above the table, in mm, is still table. Points closer than this to the plane, on the table’s side, go.')
const voxel = num('Voxel edge in mm. 0 leaves every point. Overlap of a merge is thinned to one point per voxel when this is above 0.')

const removeTable: Command<{ margin?: number; apply?: boolean }> = {
  name: 'remove_table',
  title: 'Remove the scanning table',
  description:
    'Find the large flat plane a point cloud was scanned on and, with apply, delete the points on it and within margin millimetres above it. Without apply, only reports how many points would go and the plane (nx, ny, nz, d). Undo restores the cloud. Refuses a triangle mesh.',
  input: obj({ margin, apply: bool('Delete the points. Without it, only a count comes back.') }),
  headless: true,
  run: async ({ margin: band = 1, apply = false }) => (apply ? applyTable(band) : previewTable(band)),
}

const outliers: Command<{ sigma?: number; minCluster?: number }> = {
  name: 'remove_outliers',
  title: 'Remove stray points',
  description:
    'Delete points whose distance to their neighbours is past sigma standard deviations, and connected clusters smaller than minCluster. Undo restores the cloud.',
  input: obj({
    sigma: num('How many standard deviations a point may sit from its neighbours. 2.5 by default.'),
    minCluster: num('Clusters smaller than this many points are deleted. 32 by default.'),
  }),
  headless: true,
  run: async ({ sigma = 2.5, minCluster = 32 }) => applyOutliers(sigma, minCluster),
}

const downsample: Command<{ size: number }> = {
  name: 'voxel',
  title: 'Downsample the point cloud',
  description: 'Keep one point per voxel of the given edge length, in mm: the mean of the points that fell in it. Undo restores the cloud.',
  input: obj({ size: num('Voxel edge in millimetres.') }, ['size']),
  headless: true,
  run: async ({ size }) => applyVoxel(size),
}

const normals: Command = {
  name: 'normals',
  title: 'Estimate point normals',
  description: 'Replace each point’s normal with one estimated from its neighbours, oriented out of the cloud. Undo restores the previous normals.',
  input: obj({}),
  headless: true,
  run: async () => applyNormals(),
}

const mesh: Command = {
  name: 'mesh',
  title: 'Turn the point cloud into a mesh',
  description:
    'Build triangles over the points from their neighbours and normals, and replace the scan with that mesh so Mesh Tools and the Reverse engineer can work on it. Undo restores the cloud.',
  input: obj({}),
  headless: true,
  run: async () => applyMesh(),
}

const selectMain: Command = {
  name: 'select_main',
  title: 'Select the main object',
  description: 'Mark every point of the largest connected piece of the cloud — the object, when the table and the specks are smaller pieces. A viewport shows the marking.',
  input: obj({}),
  headless: true,
  run: async () => ({ selected: await selectLargest() }),
}

const selectGrown: Command<{ vertices?: number[] }> = {
  name: 'select_connected',
  title: 'Select the connected piece',
  description:
    'Grow the current marking — or the vertices given — across neighbouring points, so one dab on the object takes the whole piece it belongs to.',
  input: obj({ vertices: { type: 'array', items: { type: 'integer' }, description: 'Point indices to grow from. The current marking, when omitted.' } }),
  headless: true,
  run: async ({ vertices }) => {
    if (vertices && vertices.length > 0) {
      const { sceneOf } = await import('../host')
      const scene = sceneOf()
      if (scene) scene.setPaintedVertices(Uint32Array.from(vertices), '#e08a3c')
    }
    return { selected: await selectConnected() }
  },
}

const invert: Command = {
  name: 'invert_selection',
  title: 'Invert the point selection',
  description: 'Mark every point that was not marked, and clear the ones that were — so a selected object becomes the surrounding points, ready to delete. Needs the viewport.',
  input: obj({}),
  scene: true,
  run: async () => {
    invertCloudSelection()
    const { sceneOf } = await import('../host')
    return { selected: sceneOf()?.paintedVertices().length ?? 0 }
  },
}

const drop: Command<{ keep?: boolean; vertices?: number[] }> = {
  name: 'delete_selection',
  title: 'Delete selected points',
  description:
    'Delete the marked points. With keep, delete everything that is not marked — keep the selection only. vertices, when given, is the selection instead of the marking. Undo restores the cloud.',
  input: obj({
    keep: bool('Keep the selection and delete the rest.'),
    vertices: { type: 'array', items: { type: 'integer' }, description: 'Point indices. The current marking, when omitted.' },
  }),
  headless: true,
  run: async ({ keep = false, vertices }) => {
    if (vertices && vertices.length > 0) {
      const { sceneOf } = await import('../host')
      const scene = sceneOf()
      if (scene) scene.setPaintedVertices(Uint32Array.from(vertices), '#e08a3c')
      else {
        // Headless: the worker takes the indices directly.
        const result = await (await import('../../app/cloudEdit')).commitCloudEdit(keep ? 'keep' : 'delete', {
          op: 'filter',
          vertices: Uint32Array.from(vertices),
          keep,
        })
        return result
      }
    }
    return deleteSelection(keep)
  },
}

const openPart: Command<{ bytes: Uint8Array; name: string; units?: MeshUnits }> = {
  name: 'open_part',
  title: 'Open another point cloud',
  description:
    'Open a second point cloud beside the scan — a PLY with no faces, or XYZ or PTS — to align and merge into it. It is drawn with the scan and is not saved until it is merged.',
  input: obj(
    {
      bytes: bytes('The file’s contents.'),
      name: str('The file name, with its extension.'),
      units: unitsSchema,
    },
    ['bytes', 'name'],
  ),
  headless: true,
  history: false,
  run: async ({ bytes: data, name, units }) => {
    const part = await openCloudPart(fileOf(data, name), (units as MeshUnits) ?? 'mm')
    return { id: part.id, name: part.name, vertices: part.positions.length / 3 }
  },
}

const parts: Command = {
  name: 'parts',
  title: 'List the other point clouds',
  description: 'The point clouds opened beside the scan, and which one a merge would use.',
  input: obj({}),
  readOnly: true,
  headless: true,
  run: async () => {
    const s = useCloudParts.getState()
    return {
      active: s.active,
      parts: s.parts.map((p) => ({ id: p.id, name: p.name, vertices: p.positions.length / 3 })),
      pairs: s.pairs.length,
    }
  },
}

const merge: Command<{ mode?: 'auto' | 'pairs'; pairs?: { scan: Vec3; part: Vec3 }[]; refine?: boolean; voxel?: number }> = {
  name: 'merge',
  title: 'Merge another point cloud',
  description:
    'Align the active extra cloud to the scan and append it. mode "auto" matches their principal frames and refines with ICP. mode "pairs" uses at least three corresponding points (each { scan, part } as xyz in mm) and, with refine, ICP after that. voxel above 0 keeps one point per cell where they overlap. Undo restores the scan from before the merge.',
  input: obj({
    mode: str('auto (the default) or pairs.'),
    pairs: {
      type: 'array',
      description: 'Corresponding points, scan then the other cloud, in mm.',
      items: obj({ scan: vec3('A point on the scan.'), part: vec3('The matching point on the other cloud.') }, ['scan', 'part']),
    },
    refine: bool('Run ICP after the pairs. On for an automatic merge always.'),
    voxel,
  }),
  headless: true,
  run: async ({ mode = 'auto', pairs: given, refine = true, voxel: cell = 0 }) => {
    const pairs = mode === 'pairs' ? (given ?? useCloudParts.getState().pairs) : undefined
    return mergeActive({ pairs, refine: mode === 'auto' ? true : refine, voxel: cell })
  },
}

export const cloudCommands = [removeTable, outliers, downsample, normals, mesh, selectMain, selectGrown, invert, drop, openPart, parts, merge]
