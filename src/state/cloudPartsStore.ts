// SPDX-License-Identifier: AGPL-3.0-only
// Point clouds opened beside the scan, to be aligned and merged into it.
// They are not the scan: a project keeps the scan, and a merge replaces
// the scan with the joined cloud. Held for the session.

import { create } from 'zustand'
import type { Vec3 } from '../core/types'

export interface CloudPart {
  id: number
  name: string
  positions: Float32Array
  normals: Float32Array
}

export interface CloudPair {
  scan: Vec3
  part: Vec3
}

interface CloudPartsState {
  parts: CloudPart[]
  /** The part a merge and the pair picks are about. */
  active: number | null
  pairs: CloudPair[]
  /** Which cloud the next click belongs to, or null when pairing is off. */
  pairing: 'scan' | 'part' | null
  /** The scan point of a pair still waiting for its match. */
  pending: Vec3 | null
  add: (part: Omit<CloudPart, 'id'>) => number
  remove: (id: number) => void
  setActive: (id: number | null) => void
  startPairs: () => void
  stopPairs: () => void
  /** A click while pairing. A scan click starts a pair; a part click closes it. */
  noteClick: (on: 'scan' | 'part', point: Vec3) => void
  clearPairs: () => void
}

let nextId = 1

export const useCloudParts = create<CloudPartsState>()((set, get) => ({
  parts: [],
  active: null,
  pairs: [],
  pairing: null,
  pending: null,
  add: (part) => {
    const id = nextId++
    set((s) => ({ parts: [...s.parts, { ...part, id }], active: id, pairs: [], pairing: null, pending: null }))
    return id
  },
  remove: (id) => set((s) => ({
    parts: s.parts.filter((p) => p.id !== id),
    active: s.active === id ? (s.parts.find((p) => p.id !== id)?.id ?? null) : s.active,
    pairs: s.active === id ? [] : s.pairs,
    pairing: s.active === id ? null : s.pairing,
    pending: s.active === id ? null : s.pending,
  })),
  setActive: (id) => set({ active: id, pairs: [], pairing: null, pending: null }),
  startPairs: () => set({ pairing: 'scan', pairs: [], pending: null }),
  stopPairs: () => set({ pairing: null, pending: null }),
  noteClick: (on, point) => {
    const s = get()
    if (s.pairing === 'scan' && on === 'scan') set({ pending: point, pairing: 'part' })
    else if (s.pairing === 'part' && on === 'part' && s.pending) {
      set({ pairs: [...s.pairs, { scan: s.pending, part: point }], pending: null, pairing: 'scan' })
    }
  },
  clearPairs: () => set({ pairs: [], pending: null, pairing: 'scan' }),
}))
