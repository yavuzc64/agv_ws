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
import { applyTransform, composeTransforms } from '../transform2d.mjs';
import { isPureTranslation } from '../realign.mjs';
import { describeTransform, saveRealignedRevision } from './realign_save.mjs';
import { cloneWaypoints, findWaypoint, makeWaypointId, setWaypointPose, waypointPose } from '../waypoints.mjs';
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

/** Geri alinabilir hizalama adimlarinin en fazla sayisi. */
const MAX_ALIGN_STEPS = 200;

/** Referans/fark denetleyicisi ve sag panel bolumu. */
/** Cift anahtari (sirasiz). */
function pairKey(first, second) {
  return first < second ? `${first}|${second}` : `${second}|${first}`;
}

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
    this.alignUndo = [];
    this.alignRedo = [];
    // Kaydedilmemis hizalamalar cift basina saklanir: harita degistirince kaybolmaz.
    this.drafts = new Map();
    this.worldFor = null;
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
      manual: button('Elle hizala', '', () => this.editor.selectTool('refalign')),
      refine: button('İnce ayar', '', () => this.refine()),
      undo: button('↶ Geri al', '', () => this.undoAlign()),
      redo: button('↷ Yinele', '', () => this.redoAlign()),
      reset: button('Sıfırla', '', () => this.resetAlignment()),
      save: button('Hizalamayı kaydet', '', () => this.save(), 'primary'),
      apply: button('Hizalamayı haritaya uygula', '', () => this.applyToReference(), 'primary'),
      zone: button('Seçili bölgeyi öbür kata kopyala', '', () => this.copyZoneToReference()),
      swap: button('Etkin ↔ referans', '', () => this.swapRoles()),
    };
    // Sahnede her zaman gorunen kisa kontrol cubugu (iki harita aciksa): panele bakmadan kullanilir.
    this.chipSelect = h('select', { title: 'Üstte gösterilecek harita', onChange: () => this.setReference(this.chipSelect.value || null) });
    this.chipMode = h('select', { title: 'Gösterim kipi', onChange: () => { this.mode = this.chipMode.value; this.refresh(); } },
      ...Object.entries(MODES).map(([key, label]) => h('option', { value: key, text: label.split(' (')[0] })));
    this.chipAlign = h('button', { type: 'button', className: 'mini-btn', text: 'Hizala', title: 'Referansı sol sürükleyerek kaydır, sağ sürükleyerek döndür (Esc: çık)', onClick: () => this.editor.selectTool('refalign') });
    this.chipOff = h('button', { type: 'button', className: 'mini-btn', text: '×', title: 'Hizalamayı bitir: Elle hizala aracını ve Çoklu harita panelini kapatır, sağ panel normal kipine döner. Üst üste görünüm açık kalır (kapatmak için soldaki listeden "kapalı").', onClick: () => this.finishAlignment() });
    this.chipSettings = h('button', { type: 'button', className: 'mini-btn', text: 'Ayarlar', title: 'Çoklu harita ayarları panelini aç/kapat (hizalama, saydamlık, kopyalama)', onClick: () => this.editor.setComparePanel(!this.editor.comparePanelOpen) });
    this.mirrorBox = h('input', { type: 'checkbox' });
    this.mirrorBox.addEventListener('change', () => this.setMirror(this.mirrorBox.checked));
    const mirrorLabel = h('label', { className: 'mirror-label', title: 'Açıkken her çizim, silme, şekil, bölge ve nokta referans haritaya da (hizalanmış konumda) eklenir; geri alma ikisini birlikte alır' }, this.mirrorBox, h('span', { text: 'İki haritaya da ekle' }));
    this.chip = h('div', { className: 'compare-chip', hidden: true },
      h('span', { className: 'chip-label', text: 'Üst üste:' }), this.chipSelect, this.chipMode, this.chipAlign, this.chipSettings, this.chipOff, mirrorLabel);
    document.getElementById('stage').append(this.chip);
    section.append(
      h('h2', { title: 'Başka bir açık haritayı üstüne yarı saydam koy; hizala; farkı gör' }, 'Çoklu harita',
        h('button', { type: 'button', className: 'mini-btn panel-close', text: 'Kapat', title: 'Paneli kapat; önceki kipin paneline dön', onClick: () => this.editor.setComparePanel(false) })),
      this.select, this.modeSelect, h('div', { className: 'row' }, h('span', { className: 'muted', text: 'Saydamlık' }), this.range),
      h('div', { className: 'selection-grid' },
        ...['Δx [m]', 'Δy [m]', 'Açı [°]'].map((label, k) => h('label', { className: 'selection-field' }, h('span', { text: label }), this.fields[k]))),
      this.group('1 · Hizala', 'Referansı elle veya otomatik oturt; her adım geri alınabilir.',
        [this.buttons.manual, this.buttons.refine, this.buttons.undo, this.buttons.redo, this.buttons.reset]),
      this.group('2 · Hatırla', 'Hizalamayı editörde sakla; haritalara dokunmaz.', [this.buttons.save]),
      this.group('3 · Kalıcı yap', 'İstersen hizayı referans haritanın yeni revizyonuna yaz.', [this.buttons.apply]),
      this.group('Diğer', '', [this.buttons.swap, this.buttons.zone]),
      this.status);
  }

  /** Panelde baslikli, kisa aciklamali bir dugme grubu olusturur. */
  group(title, hint, buttons) {
    return h('div', { className: 'compare-group' },
      h('h3', { text: title }), hint ? h('p', { className: 'muted', text: hint }) : null,
      h('div', { className: 'row' }, ...buttons));
  }

  /** Hizalama ozdese (yaklasik) esitse true. */
  isIdentityWorld() {
    const { tx, ty, theta } = this.world;
    return Math.abs(tx) < 1e-9 && Math.abs(ty) < 1e-9 && Math.abs(theta) < 1e-9;
  }

  /**
   * Dugmelerin acik/kapali durumunu ve fare ustune gelince cikan aciklamalarini gunceller.
   * Sirasi olan islemler (hizala -> kaydet -> haritaya uygula) onceki adim bitmeden kapali kalir;
   * kapali dugmenin ipucu neden kapali oldugunu soyler.
   */
  updateButtons() {
    const ref = this.refDoc();
    const has = Boolean(ref);
    const identity = this.isIdentityWorld();
    const needRef = 'Önce bir referans harita seç.';
    const rules = {
      manual: [has, needRef, 'Referansı elle oturtur: sol sürükle kaydırır, sağ sürükle döndürür (Alt+sol tık: dönme merkezi), Alt+tekerlek 0.5° döndürür, P: nokta çifti, Esc: çık. Açıkken düğme vurgulu görünür.'],
      refine: [has, needRef, 'Dış duvarlara göre otomatik iyileştirir. Önce Elle hizala ile yaklaşık oturt.'],
      undo: [this.alignUndo.length > 0, 'Geri alınacak hizalama adımı yok.', 'Son hizalama adımını (kaydırma, döndürme, ince ayar, sayı girişi, sıfırlama) geri alır. Elle hizala açıkken Ctrl+Z de bunu yapar.'],
      redo: [this.alignRedo.length > 0, 'Yinelenecek hizalama adımı yok.', 'Geri alınan hizalama adımını yineler (Ctrl+Shift+Z / Ctrl+Y).'],
      reset: [has && !identity, has ? 'Hizalama zaten özdeş.' : needRef, 'Hizalamayı özdeşe (kaydırma ve döndürme yok) döndürür; geri alınabilir.'],
      save: [has && this.dirty, has ? 'Kaydedilecek yeni bir hizalama değişikliği yok.' : needRef, 'Hizalamayı "maps/map_editor/config/alignments.yaml" dosyasında hatırlatır; böylece haritalar tekrar açılınca aynı hizayla gelir. Haritalara DOKUNMAZ.'],
      apply: [
        has && !identity && !this.dirty && !(ref && ref.isDirty()),
        !has ? needRef : identity ? 'Hizalama özdeş; uygulanacak bir şey yok.' : this.dirty
          ? 'Önce "Hizalamayı kaydet" (2).' : 'Referans haritada kaydedilmemiş değişiklik var; önce onu kaydet.',
        'Referans haritanın YENİ bir revizyonunu hizalı konumla yazar (eski revizyonlar kalır). Bundan sonra harita hep bu hizayla açılır ve Nav2 bunu okur (Etkinleştir gerekir). Açı varsa pikseller döndürülür.',
      ],
      zone: [has, needRef, 'Seçili bölgeyi (Bölge kipinde V ile seç) referans haritaya aynı dünya konumunda kopyalar.'],
      swap: [has, needRef, 'Etkin ve referans haritanın rollerini değiştirir (U); görüntü yerinde kalır.'],
    };
    for (const [key, [enabled, reason, text]] of Object.entries(rules)) {
      const element = this.buttons[key];
      element.disabled = !enabled;
      element.title = enabled ? text : `${text}\n\nŞu an kapalı: ${reason}`;
      element.classList.toggle('active', key === 'manual' && this.editor.toolName === 'refalign');
    }
    this.chipAlign.classList.toggle('active', this.editor.toolName === 'refalign');
  }

  /** Hizalama oturumunu bitirir: araci ve paneli kapatir; ust uste gorunum kalir. */
  finishAlignment() {
    if (this.editor.toolName === 'refalign') {
      this.editor.selectPreviousTool();
    }
    this.editor.setComparePanel(false);
    this.updateChip(this.candidates());
  }

  /** Su anki hizalamanin anlik goruntusu (geri alma icin). */
  snapshot() {
    return { world: { ...this.world }, method: this.method, rmsM: this.rmsM };
  }

  /** Hizalama degismeden hemen once cagrilir: onceki hali geri alma yigina koyar. */
  checkpoint() {
    this.alignUndo.push(this.snapshot());
    if (this.alignUndo.length > MAX_ALIGN_STEPS) {
      this.alignUndo.shift();
    }
    this.alignRedo = [];
    this.updateButtons();
  }

  /** Son hizalama adimini geri alir. */
  undoAlign() {
    this.stepAlign(this.alignUndo, this.alignRedo, 'Geri alınacak hizalama adımı yok.');
  }

  /** Geri alinan hizalama adimini yineler. */
  redoAlign() {
    this.stepAlign(this.alignRedo, this.alignUndo, 'Yinelenecek hizalama adımı yok.');
  }

  /** Bir yigindan anlik goruntu alip uygular; simdiki hali ters yigina koyar. */
  stepAlign(from, to, emptyMessage) {
    const same = (a, b) => Math.abs(a.tx - b.tx) < 1e-12 && Math.abs(a.ty - b.ty) < 1e-12 && Math.abs(a.theta - b.theta) < 1e-12;
    // Hicbir sey degistirmeyen (yalniz tiklanan) adimlar atlanir.
    while (from.length && same(from.at(-1).world, this.world)) {
      from.pop();
    }
    if (!from.length) {
      this.toast(emptyMessage, 'info');
      this.updateButtons();
      return;
    }
    to.push(this.snapshot());
    const target = from.pop();
    this.world = { ...target.world };
    this.method = target.method;
    this.rmsM = target.rmsM;
    this.dirty = true;
    this.refresh();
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
    this.stashDraft();
    this.world = { ...IDENTITY };
    this.method = 'identity';
    this.rmsM = null;
    this.stale = false;
    this.dirty = false;
    this.alignUndo = [];
    this.alignRedo = [];
    const active = this.editor.mapId;
    this.worldFor = this.refId ? { active, ref: this.refId } : null;
    const pair = this.pairs.find((p) => (p.a === active && p.b === this.refId) || (p.b === active && p.a === this.refId));
    if (pair) {
      const [x, y, yaw] = pair.transform;
      const stored = { tx: x, ty: y, theta: yaw };
      // Kayit b -> a; etkin b ise ters alinir.
      this.world = pair.a === active ? stored : invertTransform(stored);
      this.method = pair.method;
      this.rmsM = pair.rms_m;
      this.stale = pair.stale;
    }
    const draft = this.refId ? this.drafts.get(pairKey(active, this.refId)) : null;
    if (draft) {
      this.world = draft.active === active ? { ...draft.world } : invertTransform(draft.world);
      this.method = draft.method;
      this.rmsM = draft.rmsM;
      this.dirty = true;
    }
  }

  /** Kaydedilmemis hizalamayi, cift degismeden once bellekte saklar (kayit yapilmaz). */
  stashDraft() {
    if (!this.worldFor) {
      return;
    }
    const key = pairKey(this.worldFor.active, this.worldFor.ref);
    if (this.dirty) {
      this.drafts.set(key, { ...this.worldFor, world: { ...this.world }, method: this.method, rmsM: this.rmsM });
    } else {
      this.drafts.delete(key);
    }
  }

  /**
   * from haritasinin cercevesinden to haritasininkine bakan dunya donusumu (to -> from): ekrandaki
   * hizalama (kaydedilmemisse de), kayitli cift veya ozdes (iki harita da 'map' cercevesinde).
   */
  worldBetween(fromId, toId) {
    if (this.worldFor && this.worldFor.active === fromId && this.worldFor.ref === toId) {
      return { ...this.world };
    }
    if (this.worldFor && this.worldFor.active === toId && this.worldFor.ref === fromId) {
      return invertTransform(this.world);
    }
    const draft = this.drafts.get(pairKey(fromId, toId));
    if (draft) {
      return draft.active === fromId ? { ...draft.world } : invertTransform(draft.world);
    }
    const pair = this.pairs.find((p) => (p.a === fromId && p.b === toId) || (p.a === toId && p.b === fromId));
    if (!pair) {
      return { ...IDENTITY };
    }
    const stored = { tx: pair.transform[0], ty: pair.transform[1], theta: pair.transform[2] };
    return pair.a === fromId ? stored : invertTransform(stored);
  }

  /**
   * Haritalar arasi geciste ekranin dunyada sabit kalmasi icin hucre donusumu (to hucresi ->
   * from hucresi); cozunurlukler farkliysa null.
   */
  screenPose(fromDoc, toDoc) {
    if (!fromDoc.grid || !toDoc.grid) {
      return null;
    }
    return cellTransformFromWorld(this.worldBetween(fromDoc.mapId, toDoc.mapId),
      fromDoc.meta, fromDoc.grid.height, toDoc.meta, toDoc.grid.height);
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
        this.toast('İki haritaya da ekleme AÇIK: çizim, bölge ve noktalar referans haritaya da gider.', 'warning');
      }
    }
    this.updatePanel();
  }

  /** Ikinci kata yazim icin hedef: {doc, toRef} (etkin hucre -> referans hucre) veya null. */
  mirrorTarget() {
    const pose = this.mirror && this.refDoc() ? this.cellPose() : null;
    return pose ? { doc: this.refDoc(), toRef: invertTransform(pose) } : null;
  }

  /** Iki haritaya da ekleme aciksa bagli gecmis girdisi kimligi {id, docs}; degilse null. */
  mirrorLink() {
    const target = this.mirrorTarget();
    return target ? { id: `l${Date.now()}`, docs: [this.editor.mapId, target.doc.mapId] } : null;
  }

  /** Etkin harita cercevesindeki [x, y] noktasini referans haritanin cercevesine cevirir. */
  toRefPoint([x, y]) {
    const point = applyTransform(invertTransform(this.world), x, y);
    return [Math.round(point.x * 1e4) / 1e4, Math.round(point.y * 1e4) / 1e4];
  }

  /** Referans belgesine bagli gecmis girdisi yazar ve gorunumu/sayaci gunceller. */
  pushRefEntry(entry, link) {
    const ref = this.refDoc();
    ref.history.push({ ...entry, bounds: null, link });
    this.editor.touchDoc(ref);
    this.editor.updateEditState();
  }

  /**
   * Bolge degisikligini referans haritaya da uygular (kimlikler ayni varsayilir).
   * change: {action: 'add' | 'update' | 'delete', layer (katman nesnesi), zoneId, zone? (ekle), polygon? (guncelle)}.
   */
  mirrorZone(link, change, operation) {
    const ref = this.refDoc();
    if (!ref || !link) {
      return;
    }
    const before = cloneZones(ref.zones);
    const { layer, zoneId } = change;
    let target = findLayer(ref.zones, layer.id);
    if (change.action === 'add') {
      if (!target) {
        target = JSON.parse(JSON.stringify({ ...layer, zones: [] }));
        ref.zones.layers.push(target);
      }
      const id = target.zones.some((zone) => zone.id === zoneId) ? makeZoneId(target) : zoneId;
      target.zones.push({ id, name: change.zone.name, polygon: change.zone.polygon.map((p) => this.toRefPoint(p)),
        properties: { ...change.zone.properties } });
    } else if (target) {
      const zone = target.zones.find((item) => item.id === zoneId);
      if (zone && change.action === 'update') {
        zone.polygon = change.polygon.map((p) => this.toRefPoint(p));
      } else if (zone) {
        target.zones = target.zones.filter((item) => item.id !== zoneId);
      }
    }
    this.pushRefEntry({ kind: 'zones', before, after: cloneZones(ref.zones), operation }, link);
  }

  /**
   * Nokta degisikligini referans haritaya da uygular.
   * change: {oldId, waypoint (yeni hali, null: sil)}; referansta oldId yoksa eklenir.
   */
  mirrorWaypoint(link, change, operation) {
    const ref = this.refDoc();
    if (!ref || !link) {
      return;
    }
    const before = cloneWaypoints(ref.waypoints);
    const list = ref.waypoints.waypoints;
    const index = list.findIndex((item) => item.id === change.oldId);
    if (!change.waypoint) {
      if (index >= 0) {
        list.splice(index, 1);
      }
    } else {
      const copy = JSON.parse(JSON.stringify(change.waypoint));
      const pose = waypointPose(copy);
      const [x, y] = this.toRefPoint([pose.x, pose.y]);
      setWaypointPose(copy, { x, y, yaw: pose.yaw - this.world.theta });
      if (index >= 0) {
        list[index] = copy;
      } else {
        if (findWaypoint(ref.waypoints, copy.id)) {
          copy.id = makeWaypointId(ref.waypoints, copy.type);
        }
        list.push(copy);
      }
    }
    this.pushRefEntry({ kind: 'waypoints', before, after: cloneWaypoints(ref.waypoints), operation }, link);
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
    this.updateButtons();
  }

  /** Panel alanlarindan dunya donusumunu okur. */
  fieldsChanged() {
    const [x, y, yawDeg] = this.fields.map((input) => Number(input.value));
    if (![x, y, yawDeg].every(Number.isFinite)) {
      return;
    }
    this.checkpoint();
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
    this.checkpoint();
    this.setCellPose(result.transform, 'refine');
    this.rmsM = result.rmsCells * this.editor.view.meta.resolution;
    this.refresh();
    this.status.textContent += ` İnce ayar: RMS ${(this.rmsM * 100).toFixed(1)} cm, örtüşen %${(result.inlierRatio * 100).toFixed(0)}.`;
  }

  /** Hizalamayi ozdese doner (kaydedilene kadar yalniz gorunum). */
  resetAlignment() {
    this.checkpoint();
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
      // Kaydetmek geri alma gecmisini silmemeli: yigin yeniden yuklemeden sonra geri konur.
      const { alignUndo, alignRedo } = this;
      this.dirty = false;
      this.drafts.delete(pairKey(this.editor.mapId, this.refId));
      await this.loadAlignments();
      this.alignUndo = alignUndo;
      this.alignRedo = alignRedo;
      this.updateButtons();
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
    // Gecis ekrani dunyada sabit tutar; yeni cift icin hizalama (kaydedilmemis dahil) ters yonden okunur.
    this.editor.switchDocument(ref, { plain: true });
    this.refId = oldActive;
    this.pullWorld();
    this.refresh();
  }

  /** Panel alanlarini ve durum satirini yeniler. */
  updatePanel() {
    const candidates = this.candidates();
    if (this.editor.docs.size < 2 && this.editor.comparePanelOpen) {
      this.editor.setComparePanel(false);
    }
    this.select.replaceChildren(h('option', { value: '', text: 'Referans yok' }),
      ...candidates.map((doc) => h('option', { value: doc.mapId, text: doc.mapId })));
    this.select.value = this.refId ?? '';
    this.modeSelect.value = this.mode;
    const has = Boolean(this.refId);
    this.updateButtons();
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
    this.chipOff.disabled = !(this.editor.toolName === 'refalign' || this.editor.comparePanelOpen);
    this.chipSettings.classList.toggle('active', this.editor.comparePanelOpen);
  }

  /**
   * Hizalamayi referans haritanin yeni revizyonu olarak kalici yazar: pikseller (aci varsa
   * donmus), bolgeler ve noktalar etkin haritanin cercevesine tasinir; kayitli hizalama
   * ozdese cekilir, referansin diger haritalarla ciftleri bileske ile guncellenir.
   */
  async applyToReference() {
    const ref = this.refDoc();
    if (!ref) {
      return;
    }
    const world = { ...this.world };
    if (Math.abs(world.tx) < 1e-9 && Math.abs(world.ty) < 1e-9 && isPureTranslation(world)) {
      this.toast('Hizalama özdeş; uygulanacak bir şey yok.', 'info');
      return;
    }
    if (ref.isDirty()) {
      this.toast(`${ref.mapId} haritasında kaydedilmemiş değişiklik var; önce onu kaydet.`, 'warning');
      return;
    }
    const detail = isPureTranslation(world) ? 'Pikseller aynen kalır, yalnız origin kayar.'
      : `Açı ${((world.theta * 180) / Math.PI).toFixed(2)}°: pikseller yeniden örneklenerek döndürülür (duvarlar korunur, en çok 1 hücre kalınlaşabilir), tuval genişler.`;
    if (!window.confirm(`${ref.mapId} haritasının yeni bir revizyonu ${this.editor.mapId} ile hizalı yazılacak. ${detail}\nBölgeler ve noktalar da taşınır; eski revizyonlar silinmez. Devam edilsin mi?`)) {
      return;
    }
    const activeId = this.editor.mapId;
    const activeDoc = this.editor.doc;
    try {
      const record = await saveRealignedRevision(ref, world, {
        note: `Hizalama uygulandı (${activeId}; ${describeTransform(world)})`,
        latticeMeta: this.editor.view.meta, latticeHeight: this.editor.grid.height,
      });
      await this.rebasePairs(ref.mapId, activeId, world);
      this.drafts.delete(pairKey(activeId, ref.mapId));
      this.editor.switchDocument(ref, { plain: true });
      await this.editor.openMap(ref.mapId, record.revision);
      this.editor.switchDocument(activeDoc, { plain: true });
      await this.loadAlignments();
      this.setReference(ref.mapId);
      this.toast(`${ref.mapId} ${record.revision} olarak kaydedildi (hizalı). Nav2 için bu revizyonu "Etkinleştir".`, 'success');
    } catch (error) {
      this.toast(error.message, 'error');
    }
  }

  /**
   * Referansin cercevesi W ile degisince kayitli hizalama ciftlerini yeni cerceveye cevirir:
   * etkin harita ile cift ozdes olur, referansin diger ciftleri bileske alinir.
   */
  async rebasePairs(refId, activeId, world) {
    // activeId null: hicbir cift ozdese cekilmez (tek haritanin origin ayari).
    for (const pair of this.pairs) {
      if (pair.a !== refId && pair.b !== refId) {
        continue;
      }
      const stored = { tx: pair.transform[0], ty: pair.transform[1], theta: pair.transform[2] };
      let next;
      let method = pair.method;
      if ((pair.a === activeId && pair.b === refId) || (pair.b === activeId && pair.a === refId)) {
        next = { ...IDENTITY };
        method = 'identity';
      } else if (pair.b === refId) {
        next = composeTransforms(stored, invertTransform(world));
      } else {
        next = composeTransforms(world, stored);
      }
      await api.saveAlignment({
        a: pair.a, b: pair.b, transform: [next.tx, next.ty, next.theta], method, rms_m: pair.rms_m,
      });
    }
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

