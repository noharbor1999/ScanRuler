// SPDX-License-Identifier: AGPL-3.0-only
// Cleanup, meshing and merging for a scan that is a point cloud. The
// buttons run the same edits the cloud.* commands do. A marking made with
// the brush, window or lasso is what Delete and Keep act on; Invert flips
// it, and Select main object marks the largest connected piece.

import { useEffect, useRef, useState } from 'react'
import {
  applyMesh,
  applyNormals,
  applyOutliers,
  applyTable,
  applyVoxel,
  cloudVoxelHint,
  deleteSelection,
  invertCloudSelection,
  mergeActive,
  openCloudPart,
  previewTable,
  selectConnected,
  selectLargest,
} from '../app/cloudEdit'
import { sceneOf } from '../commands/host'
import { wordsOf, msg } from '../i18n'
import { useT } from '../i18n/react'
import { useCloudParts } from '../state/cloudPartsStore'
import { useStore } from '../state/store'
import { NumberField } from './NumberField'
import { InfoDot } from './InfoDot'

export function CloudTools() {
  const t = useT()
  const fileName = useStore((s) => s.fileName)
  const triangles = useStore((s) => s.triangleCount)
  const busy = useStore((s) => s.busy)
  const parts = useCloudParts((s) => s.parts)
  const active = useCloudParts((s) => s.active)
  const pairs = useCloudParts((s) => s.pairs)
  const pairing = useCloudParts((s) => s.pairing)
  const [margin, setMargin] = useState(1)
  const [voxel, setVoxel] = useState(1)
  const [dedupe, setDedupe] = useState(0)
  const [refine, setRefine] = useState(true)
  const input = useRef<HTMLInputElement>(null)

  useEffect(() => {
    if (triangles === 0 && fileName) setVoxel((v) => (v === 1 ? cloudVoxelHint() : v))
  }, [fileName, triangles])

  useEffect(() => {
    const scene = sceneOf()
    if (!scene) return
    scene.pairPicking = pairing !== null
    scene.onCloudPair = (hit) => useCloudParts.getState().noteClick(hit.on, hit.point)
    scene.setExtraClouds(parts)
    return () => {
      scene.pairPicking = false
      scene.onCloudPair = null
    }
  }, [pairing, parts])

  if (!fileName || triangles > 0) return null

  const run = async (job: () => Promise<unknown>) => {
    const store = useStore.getState()
    store.setError(null)
    store.setStatus(msg('status.reading'))
    try {
      await job()
    } catch (e) {
      useStore.getState().setError(wordsOf(e))
    }
  }

  return (
    <div className="group" data-test="cloud-tools">
      <div className="sec-head">
        {t('cloud.title')}
        <InfoDot title={t('cloud.title')}>
          <p>{t('cloud.info')}</p>
        </InfoDot>
      </div>
      <NumberField kind="length" label={t('cloud.table.margin')} value={margin} onCommit={setMargin} min={0} step={0.1} />
      <div className="rowbtns">
        <button type="button" disabled={busy} data-test="cloud-table-preview" onClick={() => void run(async () => {
          const r = await previewTable(margin)
          useStore.getState().setStatus(msg('cloud.status.table', { n: r.removed }))
        })}>{t('cloud.table.preview')}</button>
        <button type="button" disabled={busy} data-test="cloud-table" onClick={() => void run(async () => {
          const r = await applyTable(margin)
          useStore.getState().setStatus(msg('cloud.status.done', { removed: r.removed, vertices: r.vertices }))
        })}>{t('cloud.table')}</button>
      </div>
      <button type="button" className="block" disabled={busy} data-test="cloud-outliers" onClick={() => void run(async () => {
        const r = await applyOutliers(2.5, 32)
        useStore.getState().setStatus(msg('cloud.status.done', { removed: r.removed, vertices: r.vertices }))
      })}>{t('cloud.outliers')}</button>
      <NumberField kind="length" label={t('cloud.voxel.size')} value={voxel} onCommit={setVoxel} min={0.01} step={0.1} />
      <button type="button" className="block" disabled={busy} data-test="cloud-voxel" onClick={() => void run(async () => {
        const r = await applyVoxel(voxel)
        useStore.getState().setStatus(msg('cloud.status.done', { removed: r.removed, vertices: r.vertices }))
      })}>{t('cloud.voxel')}</button>
      <div className="rowbtns">
        <button type="button" disabled={busy} data-test="cloud-normals" onClick={() => void run(async () => {
          const r = await applyNormals()
          useStore.getState().setStatus(msg('cloud.status.done', { removed: 0, vertices: r.vertices }))
        })}>{t('cloud.normals')}</button>
        <button type="button" disabled={busy} data-test="cloud-mesh" onClick={() => void run(async () => {
          const r = await applyMesh()
          useStore.getState().setStatus(msg('cloud.status.mesh', { triangles: r.triangles }))
        })}>{t('cloud.mesh')}</button>
      </div>
      <div className="rowbtns">
        <button type="button" disabled={busy} data-test="cloud-select-main" onClick={() => void run(async () => {
          const n = await selectLargest()
          useStore.getState().setStatus(msg('cloud.status.selected', { n }))
        })}>{t('cloud.selectMain')}</button>
        <button type="button" disabled={busy} data-test="cloud-select-connected" onClick={() => void run(async () => {
          const n = await selectConnected()
          useStore.getState().setStatus(msg('cloud.status.selected', { n }))
        })}>{t('cloud.selectConnected')}</button>
      </div>
      <div className="rowbtns">
        <button type="button" disabled={busy} data-test="cloud-invert" onClick={() => {
          try {
            invertCloudSelection()
            const n = sceneOf()?.paintedVertices().length ?? 0
            useStore.getState().setStatus(msg('cloud.status.selected', { n }))
          } catch (e) {
            useStore.getState().setError(wordsOf(e))
          }
        }}>{t('cloud.invert')}</button>
        <button type="button" disabled={busy} data-test="cloud-delete" onClick={() => void run(async () => {
          const r = await deleteSelection(false)
          useStore.getState().setStatus(msg('cloud.status.done', { removed: r.removed, vertices: r.vertices }))
        })}>{t('cloud.delete')}</button>
      </div>
      <button type="button" className="block" disabled={busy} data-test="cloud-keep" onClick={() => void run(async () => {
        const r = await deleteSelection(true)
        useStore.getState().setStatus(msg('cloud.status.done', { removed: r.removed, vertices: r.vertices }))
      })}>{t('cloud.keep')}</button>

      <div className="sec-head">{t('cloud.other')}</div>
      <input ref={input} type="file" accept=".ply,.xyz,.pts" hidden data-test="cloud-part-file" onChange={(e) => {
        const file = e.target.files?.[0]
        e.target.value = ''
        if (file) void run(() => openCloudPart(file))
      }} />
      <button type="button" className="block" disabled={busy} data-test="cloud-part-open" onClick={() => input.current?.click()}>{t('cloud.other.open')}</button>
      {parts.map((p) => (
        <button key={p.id} type="button" className={p.id === active ? 'on block' : 'block'} onClick={() => useCloudParts.getState().setActive(p.id)}>
          {p.name}
        </button>
      ))}
      {parts.length > 0 && (
        <>
          <button type="button" className="block" disabled={busy} data-test="cloud-merge-auto" onClick={() => void run(async () => {
            const r = await mergeActive({ refine: true, voxel: dedupe })
            useStore.getState().setStatus(msg('cloud.status.merged', { vertices: r.vertices, rms: r.rms.toFixed(3) }))
          })}>{t('cloud.mergeAuto')}</button>
          <button type="button" disabled={busy} data-test="cloud-pairs" onClick={() => {
            const s = useCloudParts.getState()
            if (s.pairing) s.stopPairs()
            else s.startPairs()
          }}>{pairing ? t('cloud.pairs.stop') : t('cloud.pairs')}</button>
          {pairing && <p className="hint">{t('cloud.pairs.hint')} {pairs.length}</p>}
          <label className="checkrow">
            <input type="checkbox" checked={refine} onChange={(e) => setRefine(e.target.checked)} />
            <span>{t('cloud.refine')}</span>
          </label>
          <NumberField kind="length" label={t('cloud.dedupe')} value={dedupe} onCommit={setDedupe} min={0} step={0.1} />
          <button type="button" className="block" disabled={busy || pairs.length < 3} data-test="cloud-merge-pairs" onClick={() => void run(async () => {
            const r = await mergeActive({ pairs, refine, voxel: dedupe })
            useStore.getState().setStatus(msg('cloud.status.merged', { vertices: r.vertices, rms: r.rms.toFixed(3) }))
          })}>{t('cloud.mergePairs')}</button>
        </>
      )}
    </div>
  )
}
