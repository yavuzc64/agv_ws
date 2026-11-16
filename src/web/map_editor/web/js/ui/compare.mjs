// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Ust uste gorunum: etkin haritanin ustune baska bir acik haritayi (kat) yari saydam,
 * renkli veya fark olarak gosterir ve iki harita arasindaki hizalamayi yonetir.
 *
 * Hizalama harita dosyalarina yazilmaz (yalniz editor bilgisi): sunucuda
 * maps/map_editor/config/alignments.yaml. Donusum, referans haritanin map cercevesindeki bir
 * noktanin etkin haritanin cercevesindeki karsiligidir (metre, rad). Ekranda katman, bu
 * donusumun hucre cercevesindeki karsiligiyla (cellTransformFromWorld) konumlanir.
 */

import * as api from '../api.mjs';
import { diffGrids, refineAlignment, DIFF } from '../align.mjs';
import { FREE, Grid, OCCUPIED, UNKNOWN } from '../grid.mjs';
import { buildPalette, VALUE_COLORS } from '../tile_layer.mjs';
import {
  cellTransformFromWorld, IDENTITY, invertTransform, worldTransformFromCell,
} from '../transform2d.mjs';
import { cloneZones, findLayer, findZone, makeZoneId } from '../zones.mjs';
import { applyTransform } from '../transform2d.mjs';
import { h } from './dom.mjs';

/** Gorunum kipleri ve adlari. */
const MODES = { color: 'Renkli (referans dolusu pembe)', normal: 'Normal (yarı saydam)', diff: 'Fark (yeşil/kırmızı)' };
/** Renkli kipte referansin dolu hucre rengi; digerleri saydam. */
const REF_COLOR = [236, 72, 153];
/** Fark paletinin renkleri (DIFF degerleri). */
const DIFF_COLORS = {
  [DIFF.NONE]: [0, 0, 0, 0],
  [DIFF.ACTIVE_ONLY]: [52, 211, 153, 235],
  [DIFF.REF_ONLY]: [248, 113, 113, 235],
  [DIFF.BOTH]: [100, 116, 139, 110],
};
/** Fark yeniden hesabinin duzenleme sonrasi bekleme suresi [ms]. */
const DIFF_DELAY_MS = 300;
/** Varsayilan saydamlik. */
const DEFAULT_OPACITY = 0.6;

/** Referans/fark denetleyicisi ve sag panel bolumu. */
export class CompareController {
  /** Bolumu kurar; alignments sunucudan yuklenir. */
  constructor(editor, section, toast) {
    this.editor = editor;
    this.toast = toast;
    this.refId = null;
    this.mode = 'color';
    this.opacity = DEFAULT_OPACITY;
    this.world = { ...IDENTITY };
    this.method = 'identity';
    this.rmsM = null;
    this.dirty = false;
    this.pairs = [];
    this.timer = null;
    this.diffGrid = null;
    this.mirror = false;
    this.palettes = {
      normal: buildPalette(VALUE_COLORS),
      color: buildPalette({ [OCCUPIED]: REF_COLOR, [FREE]: [0, 0, 0, 0], [UNKNOWN]: [0, 0, 0, 0] }),
      diff: buildPalette(DIFF_COLORS),
    };
    this.build(section);
    this.loadAlignments();
  }

  /** Panel bolumunu kurar. */
  build(section) {
    this.section = section;
    this.select = h('select', { title: 'Üst üste gösterilecek harita (kat)', onChange: () => this.setReference(this.select.value || null) });
    this.modeSelect = h('select', { title: 'Gösterim kipi', onChange: () => { this.mode = this.modeSelect.value; this.refresh(); } },
      ...Object.entries(MODES).map(([key, label]) => h('option', { value: key, text: label })));
    this.range = h('input', { type: 'range', min: 5, max: 100, value: this.opacity * 100, title: 'Saydamlık',
      onInput: () => { this.opacity = this.range.value / 100; this.applyOpacity(); } });
    this.fields = ['x', 'y', 'yaw'].map((name) => {
      const input = h('input', { type: 'number', step: name === 'yaw' ? 0.05 : 0.01,
        title: { x: 'Referansın x ofseti [m]', y: 'Referansın y ofseti [m]', yaw: 'Referansın dönüşü [°] (saat yönünün tersi +)' }[name] });
      input.addEventListener('change', () => this.fieldsChanged());
      return input;
    });
    this.status = h('p', { className: 'muted compare-status' });
    const button = (label, title, onClick, extra = '') => h('button', { type: 'button', className: `mini-btn ${extra}`.trim(), text: label, title, onClick });
    this.buttons = {
      manual: button('Elle hizala', 'Sürükle: kaydır, Q/W: döndür, P: nokta çifti, Esc: çık', () => this.editor.selectTool('refalign')),
      refine: button('İnce ayar', 'Dış duvarlara göre otomatik iyileştirir (önce yaklaşık hizala)', () => this.refine()),
      reset: button('Sıfırla', 'Hizalamayı özdeşe döndür', () => this.resetAlignment()),
      save: button('Hizalamayı kaydet', 'maps/map_editor/config/alignments.yaml', () => this.save(), 'primary'),
      zone: button('Seçili bölgeyi öbür kata kopyala', 'Seçili bölgeyi (Bölge kipinde V ile seç) referans haritaya aynı dünya konumunda kopyalar', () => this.copyZoneToReference()),
      swap: button('Etkin ↔ referans', 'Etkin katı değiştir (U); görüntü yerinde kalır', () => this.swapRoles()),
    };
    // Sahnede her zaman gorunen kisa kontrol cubugu (iki harita aciksa): panele bakmadan kullanilir.
    this.chipSelect = h('select', { title: 'Üstte gösterilecek harita', onChange: () => this.setReference(this.chipSelect.value || null) });
    this.chipMode = h('select', { title: 'Gösterim kipi', onChange: () => { this.mode = this.chipMode.value; this.refresh(); } },
      ...Object.entries(MODES).map(([key, label]) => h('option', { value: key, text: label.split(' (')[0] })));
    this.chipAlign = h('button', { type: 'button', className: 'mini-btn', text: 'Hizala', title: 'Referansı sürükleyerek kaydır, Q/W ile döndür (Esc: çık)', onClick: () => this.editor.selectTool('refalign') });
    this.chipOff = h('button', { type: 'button', className: 'mini-btn', text: '×', title: 'Üst üste gösterimi kapat', onClick: () => this.setReference(null) });
    this.chip = h('div', { className: 'compare-chip', hidden: true },
      h('span', { className: 'chip-label', text: 'Üst üste:' }), this.chipSelect, this.chipMode, this.chipAlign, this.chipOff);
    document.getElementById('stage').append(this.chip);
    this.mirrorBox = h('input', { type: 'checkbox', title: 'Açıkken her çizim/silme/şekil referans haritaya da (hizalanmış konumda) yazılır; geri alma ikisini birlikte alır' });
    this.mirrorBox.addEventListener('change', () => this.setMirror(this.mirrorBox.checked));
    section.append(
      h('h2', { text: 'Üst üste', title: 'Başka bir açık haritayı üstüne yarı saydam koy; hizala; farkı gör' }),
      this.select, this.modeSelect, h('div', { className: 'row' }, h('span', { className: 'muted', text: 'Saydamlık' }), this.range),
      h('div', { className: 'selection-grid' },
        ...['Δx [m]', 'Δy [m]', 'Açı [°]'].map((label, k) => h('label', { className: 'selection-field' }, h('span', { text: label }), this.fields[k]))),
      h('div', { className: 'row' }, this.buttons.manual, this.buttons.refine, this.buttons.reset),
      h('div', { className: 'row' }, this.buttons.save, this.buttons.swap),
      h('label', { className: 'check-row', title: 'Aynı çözünürlükteki iki haritaya aynı anda çiz' }, this.mirrorBox, h('span', { text: 'İki kata birden çiz' })),
      h('div', { className: 'row' }, this.buttons.zone),
      this.status);
  }

  /** Sunucudaki hizalamalari yukler (sunucuya ulasilamazsa sessizce bos). */
  async loadAlignments() {
    try {
      this.pairs = (await api.getAlignments()).pairs;
    } catch {
      this.pairs = [];
    }
    this.pullWorld();
    this.refresh();
  }

  /** Etkin harita icin referans acikken kayitli donusumu (referans -> etkin) belirler. */
  pullWorld() {
    this.world = { ...IDENTITY };
    this.method = 'identity';
    this.rmsM = null;
    this.stale = false;
    this.dirty = false;
    const active = this.editor.mapId;
    const pair = this.pairs.find((p) => (p.a === active && p.b === this.refId) || (p.b === active && p.a === this.refId));
    if (!pair) {
      return;
    }
    const [x, y, yaw] = pair.transform;
    const stored = { tx: x, ty: y, theta: yaw };
    // Kayit b -> a; etkin b ise ters alinir.
    this.world = pair.a === active ? stored : invertTransform(stored);
    this.method = pair.method;
    this.rmsM = pair.rms_m;
    this.stale = pair.stale;
  }

  /** Referans olarak secilebilecek (etkin olmayan) acik haritalar. */
  candidates() {
    return [...this.editor.docs.values()].filter((doc) => doc.mapId !== this.editor.mapId && doc.grid);
  }

  /** Referans harita belgesi (yoksa null). */
  refDoc() {
    return this.refId ? this.editor.docs.get(this.refId) ?? null : null;
  }

  /** Referansi secer (null: kaldir). */
  setReference(refId) {
    this.refId = refId;
    this.pullWorld();
    this.refresh();
    this.editor.updateEditState();
  }

  /** Acik belgeler veya etkin belge degisti: gecersiz referansi birakir ve gorunumu yeniler. */
  onDocsChanged() {
    if (this.refId && (this.refId === this.editor.mapId || !this.editor.docs.has(this.refId))) {
      this.refId = null;
    }
    if (!this.refId && this.candidates().length === 1 && this.editor.docs.size === 2 && this.autoPick) {
      this.refId = this.candidates()[0].mapId;
    }
    if (!this.refId) {
      this.mirror = false;
    }
    this.pullWorld();
    this.refresh();
  }

  /** "Iki kata birden ciz" kipini acar/kapatir (yalniz hizali referans ve ayni cozunurlukle). */
  setMirror(on) {
    if (on && !this.cellPose()) {
      this.mirror = false;
      this.toast('Önce aynı çözünürlükte bir referans seç.', 'warning');
    } else {
      this.mirror = on;
      if (on) {
        this.toast('İki kata birden çizim AÇIK: her yazım referans haritaya da gider.', 'warning');
      }
    }
    this.updatePanel();
  }

  /** Ikinci kata yazim icin hedef: {doc, toRef} (etkin hucre -> referans hucre) veya null. */
  mirrorTarget() {
    const pose = this.mirror && this.refDoc() ? this.cellPose() : null;
    return pose ? { doc: this.refDoc(), toRef: invertTransform(pose) } : null;
  }

  /** Referans haritanin hucreleri degisti (iki kata cizim, geri alma, kopyalama): gorunum yenilenir. */
  refEditedBounds(bounds) {
    if (!this.refDoc()) {
      return;
    }
    if (this.mode === 'diff') {
      this.scheduleDiff();
      return;
    }
    this.editor.view.refLayer.markDirty(bounds);
    this.editor.view.scheduleFrame();
  }

  /** Seçili bolgeyi referans haritaya ayni dunya konumunda (hizalama donusumuyle) kopyalar. */
  copyZoneToReference() {
    const ref = this.refDoc();
    const selected = this.editor.selectedZone;
    const zone = selected ? findZone(this.editor.zones, selected) : null;
    if (!ref || !zone) {
      this.toast('Önce Bölge kipinde bir bölge seç.', 'warning');
      return;
    }
    const layer = findLayer(this.editor.zones, selected.layerId);
    const inverse = invertTransform(this.world);
    const polygon = zone.polygon.map(([x, y]) => {
      const point = applyTransform(inverse, x, y);
      return [Math.round(point.x * 1e4) / 1e4, Math.round(point.y * 1e4) / 1e4];
    });
    const before = cloneZones(ref.zones);
    let target = findLayer(ref.zones, layer.id);
    if (!target) {
      target = { ...JSON.parse(JSON.stringify({ ...layer, zones: [] })) };
      ref.zones.layers.push(target);
    }
    target.zones.push({ id: makeZoneId(target), name: zone.name, polygon, properties: { ...zone.properties } });
    ref.history.push({
      kind: 'zones', before, after: cloneZones(ref.zones), bounds: null,
      operation: { tool: 'zone-copy-from', from: this.editor.mapId, layer: layer.id, zone: selected.zoneId },
    });
    this.editor.touchDoc(ref);
    this.editor.updateEditState();
    this.toast(`Bölge ${ref.mapId} haritasına kopyalandı (orada kaydet).`, 'success');
  }

  /** Referans (hucre -> hucre) konumu; cozunurluk farkliysa null. */
  cellPose() {
    const ref = this.refDoc();
    const { grid, view } = this.editor;
    if (!ref || !grid) {
      return null;
    }
    return cellTransformFromWorld(this.world, view.meta, grid.height, ref.meta, ref.grid.height);
  }

  /** Hucre cercevesindeki yeni konumu dunya donusumune cevirip kaydeder (kirli yapar). */
  setCellPose(pose, method = 'manual') {
    const ref = this.refDoc();
    const { grid, view } = this.editor;
    const world = worldTransformFromCell(pose, view.meta, grid.height, ref.meta, ref.grid.height);
    this.world = world;
    this.method = method;
    this.dirty = true;
    this.rmsM = null;
    view.setReferencePose(this.mode === 'diff' ? IDENTITY : pose);
    this.scheduleDiff();
    this.updateFields();
  }

  /** Panel alanlarindan dunya donusumunu okur. */
  fieldsChanged() {
    const [x, y, yawDeg] = this.fields.map((input) => Number(input.value));
    if (![x, y, yawDeg].every(Number.isFinite)) {
      return;
    }
    this.world = { tx: x, ty: y, theta: (yawDeg * Math.PI) / 180 };
    this.method = 'manual';
    this.dirty = true;
    this.rmsM = null;
    this.refresh();
  }

  /** Gorunumu referansa ve kipe gore yeniden kurar. */
  refresh() {
    const { view, grid } = this.editor;
    const ref = this.refDoc();
    this.updatePanel();
    this.editor.refreshTabs();
    this.editor.measure.setReference(this.refDoc() ? this.refId : null);
    if (!ref || !grid) {
      view.clearReference();
      return;
    }
    const pose = this.cellPose();
    if (!pose) {
      view.clearReference();
      this.status.textContent = 'Çözünürlükler farklı: üst üste gösterilemez.';
      return;
    }
    if (this.mode === 'diff') {
      this.diffGrid = new Grid(grid.width, grid.height, diffGrids(grid, ref.grid, pose));
      view.setReference(this.diffGrid, this.palettes.diff, IDENTITY);
    } else {
      view.setReference(ref.grid, this.palettes[this.mode], pose);
    }
    this.applyOpacity();
  }

  /** Saydamlik degerini katmana yazar. */
  applyOpacity() {
    this.editor.view.refLayer.container.style.opacity = String(this.mode === 'diff' ? 1 : this.opacity);
  }

  /** Etkin harita duzenlendi: fark kipindeyse gecikmeli yeniden hesaplar. */
  onActiveEdited() {
    if (this.refId && this.mode === 'diff') {
      this.scheduleDiff();
    }
  }

  /** Farki gecikmeli yeniden hesaplar. */
  scheduleDiff() {
    if (this.mode !== 'diff' || !this.refDoc()) {
      return;
    }
    clearTimeout(this.timer);
    this.timer = setTimeout(() => {
      const ref = this.refDoc();
      const pose = this.cellPose();
      const { grid, view } = this.editor;
      if (!ref || !pose || !this.diffGrid || this.diffGrid.width !== grid.width) {
        return;
      }
      this.diffGrid.data.set(diffGrids(grid, ref.grid, pose));
      view.refLayer.markDirty({ x0: 0, y0: 0, x1: grid.width - 1, y1: grid.height - 1 });
      view.scheduleFrame();
    }, DIFF_DELAY_MS);
  }

  /** I tusu basili iken yalniz referansi (etkin gizli) gosterir. */
  setFlash(on) {
    if (!this.refDoc()) {
      return;
    }
    this.editor.view.layer.style.visibility = on ? 'hidden' : '';
    this.editor.view.refLayer.container.style.opacity = on ? '1' : String(this.mode === 'diff' ? 1 : this.opacity);
  }

  /** Dis duvarlara gore otomatik ince ayar yapar. */
  async refine() {
    const ref = this.refDoc();
    const pose = this.cellPose();
    if (!ref || !pose) {
      return;
    }
    this.status.textContent = 'İnce ayar hesaplanıyor…';
    await new Promise((resolve) => setTimeout(resolve, 20));
    const result = refineAlignment(this.editor.grid, ref.grid, pose);
    if (!result) {
      this.status.textContent = 'İnce ayar için iki haritada da dolu hücre gerekli.';
      return;
    }
    this.setCellPose(result.transform, 'refine');
    this.rmsM = result.rmsCells * this.editor.view.meta.resolution;
    this.refresh();
    this.status.textContent += ` İnce ayar: RMS ${(this.rmsM * 100).toFixed(1)} cm, örtüşen %${(result.inlierRatio * 100).toFixed(0)}.`;
  }

  /** Hizalamayi ozdese doner (kaydedilene kadar yalniz gorunum). */
  resetAlignment() {
    this.world = { ...IDENTITY };
    this.method = 'identity';
    this.rmsM = null;
    this.dirty = true;
    this.refresh();
  }

  /** Hizalamayi sunucuya kaydeder. */
  async save() {
    if (!this.refId) {
      return;
    }
    try {
      await api.saveAlignment({
        a: this.editor.mapId, b: this.refId, transform: [this.world.tx, this.world.ty, this.world.theta],
        method: this.method, rms_m: this.rmsM,
      });
      await this.loadAlignments();
      this.toast('Hizalama kaydedildi (haritalara dokunulmadı).', 'success');
    } catch (error) {
      this.toast(error.message, 'error');
    }
  }

  /** Etkin ve referans katlari yer degistirir; ekrandaki goruntu kipirdamaz. */
  swapRoles() {
    const ref = this.refDoc();
    if (!ref) {
      return;
    }
    const oldActive = this.editor.mapId;
    const pose = this.cellPose();
    const inverse = invertTransform(this.world);
    this.editor.switchDocument(ref, { keepScreen: pose });
    this.refId = oldActive;
    this.world = inverse;
    this.refresh();
  }

  /** Panel alanlarini ve durum satirini yeniler. */
  updatePanel() {
    const candidates = this.candidates();
    this.section.hidden = this.editor.docs.size < 2;
    this.select.replaceChildren(h('option', { value: '', text: 'Referans yok' }),
      ...candidates.map((doc) => h('option', { value: doc.mapId, text: doc.mapId })));
    this.select.value = this.refId ?? '';
    this.modeSelect.value = this.mode;
    const has = Boolean(this.refId);
    for (const key of ['manual', 'refine', 'reset', 'save', 'swap', 'zone']) {
      this.buttons[key].disabled = !has;
    }
    this.mirrorBox.disabled = !has;
    this.mirrorBox.checked = this.mirror;
    document.body.dataset.mirror = this.mirror ? '1' : '';
    this.updateChip(candidates);
    this.updateFields();
    const label = { identity: 'özdeş (kayıt yok)', manual: 'elle', point_pairs: 'nokta çiftleri', refine: 'ince ayar' }[this.method];
    this.status.textContent = has
      ? `Hizalama: ${label}${this.rmsM !== null ? `, RMS ${(this.rmsM * 100).toFixed(1)} cm` : ''}${this.dirty ? ' · KAYDEDİLMEDİ' : ''}${this.stale ? ' · harita değişmiş (eski)' : ''}`
      : 'İkinci bir harita açıp referans seç.';
  }

  /** Sahnedeki kontrol cubugunu (iki harita aciksa) gunceller. */
  updateChip(candidates) {
    this.chip.hidden = this.editor.docs.size < 2;
    this.chipSelect.replaceChildren(h('option', { value: '', text: 'kapalı' }),
      ...candidates.map((doc) => h('option', { value: doc.mapId, text: doc.mapId })));
    this.chipSelect.value = this.refId ?? '';
    this.chipMode.value = this.mode;
    const has = Boolean(this.refId);
    this.chipMode.disabled = !has;
    this.chipAlign.disabled = !has;
    this.chipOff.disabled = !has;
  }

  /** Sayisal alanlari dunya donusumuyle doldurur. */
  updateFields() {
    const [x, y, yaw] = this.fields;
    x.value = this.world.tx.toFixed(3);
    y.value = this.world.ty.toFixed(3);
    yaw.value = ((this.world.theta * 180) / Math.PI).toFixed(3);
    for (const input of this.fields) {
      input.disabled = !this.refId;
    }
  }
}

