// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Acik haritalarin sekme cubugu (ust cubukta). Yalniz iki veya daha fazla harita aciksa
 * gorunur. Sekme degistirmek degisiklikleri atmaz; kapatmak kirli haritada onay ister.
 */

import { h } from './dom.mjs';

/** Sekme cubugu. */
export class DocTabs {
  /** Cubugu kap ogeye baglar; onSelect(mapId) ve onClose(mapId) olaylari verilir. */
  constructor(container, { onSelect, onClose }) {
    this.container = container;
    this.onSelect = onSelect;
    this.onClose = onClose;
  }

  /** Sekmeleri belgelerden yeniden cizer; referans haritanin sekmesi isaretlenir. */
  render(docs, activeId, referenceId) {
    this.container.hidden = docs.size < 2;
    const tabs = [...docs.values()].map((doc) => h('div', {
      className: `doc-tab${doc.mapId === activeId ? ' active' : ''}${doc.mapId === referenceId ? ' reference' : ''}`,
      role: 'tab', title: doc.mapId === referenceId ? `${doc.mapId} (üst üste referans)` : doc.mapId,
      onClick: () => this.onSelect(doc.mapId),
    },
    h('span', { text: doc.mapId }),
    doc.isDirty() ? h('span', { className: 'dirty', text: '●', title: 'Kaydedilmedi' }) : null,
    h('button', {
      type: 'button', className: 'close', text: '×', title: 'Kapat',
      onClick: (event) => { event.stopPropagation(); this.onClose(doc.mapId); },
    })));
    this.container.replaceChildren(...tabs);
  }
}
