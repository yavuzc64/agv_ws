// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Analiz kipinin yoneticisi: profil, rapor, katmanlar ve worker istekleri.
 * main.mjs yalnizca onMapLoaded / onEdited / gateInfo uclarini kullanir.
 */

import { planVirtualWall } from '../filters/gaps.mjs';
import {
  hasCanonicalValues, labelsFromPixels, L_OCC, representativeValues,
} from '../filters/labels.mjs';
import { STEP_ORDER, STEPS } from '../filters/steps.mjs';
import { findLayer, makeZoneId } from '../zones.mjs';
import { AnalysisOverlay, MARK_COLORS } from './analysis_overlay.mjs';
import { ProfileCard } from './analysis_profile.mjs';
import { ReportCard } from './analysis_report.mjs';
import { h } from './dom.mjs';
import { AnalysisRunner } from './analysis_runner.mjs';
import { StepCard } from './analysis_steps.mjs';

/** Duzenlemeden sonra raporu baslatmadan once beklenen sure [ms]. */
const AUTO_DELAY_MS = 600;

/** Profil formu yazilirken analizi baslatmadan once beklenen sure [ms]. */
const PROFILE_DELAY_MS = 400;

/** Bir uygulamada en cok bu kadar geri alma adimi olusur (cok adayda adaylar gruplanir). */
const MAX_APPLY_STEPS = 500;

/** Bir belgenin analiz durumu: koruma, tohumlar, baseline, son sonuc ve duzenleme surumu. */
export function createAnalysisState() {
  return {
    protect: null,
    seeds: [],
    outsideSeeds: [],
    activeCard: null,
    result: null,
    basePixels: null,
    baselineProfileKey: null,
    editVersion: 0,
  };
}

/** Analiz panelinin denetleyicisi. */
export class AnalysisPanel {
  /** Kartlari paneldeki bolume, canvas'i analiz katmanina kurar. */
  constructor(editor, { section, layer, toast, profileHost }) {
    this.editor = editor;
    this.toast = toast;
    this.runner = new AnalysisRunner();
    this.overlay = new AnalysisOverlay(layer);
    this.params = {};
    this.auto = true;
    this.timer = null;
    this.profileCard = new ProfileCard({
      onChange: () => {
        this.updateRobotRow();
        this.onProfileChanged();
      },
    });
    this.reportCard = new ReportCard({
      onRun: () => this.run(),
      onFlags: (flags) => this.overlay.setFlags(flags),
      onAutoChange: (value) => { this.auto = value; },
    });
    this.overlay.setFlags(this.reportCard.flags);
    this.cards = STEP_ORDER.map((id) => new StepCard(STEPS[id], {
      onFind: (card) => this.findCandidates(card),
      onApply: (card) => this.applyCard(card),
      onFocus: (candidate) => this.focusCandidate(candidate),
      onSelection: (card) => this.showCandidates(card),
    }));
    this.robotText = h('span', {});
    this.robotRow = h('div', { className: 'an-robot', title: 'Analiz robot ölçülerine göre çalışır' }, this.robotText,
      h('button', { className: 'mini-btn', type: 'button', text: 'Profil…', title: 'Robot / Nav2 profilini aç',
        onClick: () => this.openProfile() }));
    profileHost.append(this.profileCard.element);
    section.append(this.robotRow, this.reportCard.element, ...this.cards.map((card) => card.element));
    this.updateRobotRow();
    this.profileCard.load();
  }

  /** Etkin belgenin analiz durumu; belge basina bir tanedir ve ilk erisimde kurulur. */
  get state() {
    const doc = this.editor.doc;
    if (!doc.analysisState) {
      doc.analysisState = createAnalysisState();
    }
    return doc.analysisState;
  }

  /** Analiz bu harita ve profil icin yapilabilir mi; yapilamiyorsa nedenini verir. */
  unavailableReason() {
    const meta = this.editor.view.meta;
    if (!this.editor.grid || !meta) {
      return 'harita yüklü değil';
    }
    if (meta.mode !== 'trinary' || !hasCanonicalValues(meta)) {
      return 'harita trinary değil veya eşikler alışılmadık; filtreler kapalı';
    }
    if (!this.profileCard.profile.can_reach) {
      return 'robot profili eksik';
    }
    return null;
  }

  /** Robot profili diyalogunu acar (ust cubuktaki dugme de bunu kullanir). */
  openProfile() {
    document.getElementById('profile-dialog').showModal();
  }

  /** Analiz sekmesindeki kisa robot satirini profile gore yeniler. */
  updateRobotRow() {
    const profile = this.profileCard.profile;
    const width = profile.robot_min_width_m;
    this.robotText.textContent = profile.can_reach
      ? `Robot: ${width.toFixed(2)} m genişlik` : 'Robot profili eksik';
    this.robotRow.classList.toggle('missing', !profile.can_reach);
  }

  /** Analiz kipine gecilince raporu ve aday gosterimini tazeler. */
  onShown() {
    const gate = this.gateInfo();
    this.reportCard.setReport(gate.report, !gate.fresh);
    if (this.activeCard) {
      this.showCandidates(this.activeCard);
    }
  }

  /** Yeni harita/revizyon yuklendi: baseline'i kaydeder ve analizi baslatir. */
  onMapLoaded() {
    const grid = this.editor.grid;
    this.overlay.setSize(grid.width, grid.height);
    this.basePixels = grid.data.slice();
    this.baselineProfileKey = null;
    this.result = null;
    this.editVersion = 0;
    this.reportCard.setReport(null, false);
    this.protect = null;
    this.seeds = [];
    this.outsideSeeds = [];
    this.activeCard = null;
    this.overlay.setProtect(null);
    this.overlay.setCandidates([]);
    this.updateMarks();
    for (const card of this.cards) card.invalidate();
    this.run();
  }

  /** Baska bir acik haritaya gecildi: o belgenin analiz durumunu ekrana getirir (baseline korunur). */
  onActivated() {
    clearTimeout(this.timer);
    clearTimeout(this.listTimer);
    const grid = this.editor.grid;
    this.overlay.setSize(grid.width, grid.height);
    this.overlay.setProtect(this.protect);
    this.overlay.setCandidates([]);
    this.updateMarks();
    for (const card of this.cards) card.invalidate();
    if (this.result) {
      this.overlay.setData(this.result);
      const stale = this.result.version !== this.editVersion;
      this.reportCard.setReport(this.result.report, stale);
      if (stale && this.auto) {
        this.run();
      }
    } else {
      this.reportCard.setReport(null, false);
      this.overlay.setData({ overlay: null, diff: null, cost: null });
      this.run();
    }
  }

  /** Harita duzenlendi (cizim, geri al, yinele, aday uygulama). */
  onEdited() {
    this.editVersion += 1;
    const visibleCard = this.activeCard && this.activeCard.candidates.length > 0 ? this.activeCard : null;
    for (const card of this.cards) card.invalidate();
    if (visibleCard) {
      clearTimeout(this.listTimer);
      this.listTimer = setTimeout(() => this.findCandidates(visibleCard), AUTO_DELAY_MS);
    }
    this.overlay.setCandidates([]);
    this.updateMarks();
    if (this.result) {
      this.reportCard.setReport(this.result.report, true);
    }
    if (this.auto) {
      clearTimeout(this.timer);
      this.timer = setTimeout(() => this.run(), AUTO_DELAY_MS);
    }
  }

  /** Profil degisti: baseline yeniden hesaplanir. */
  onProfileChanged() {
    clearTimeout(this.timer);
    this.timer = setTimeout(() => {
      if (this.editor.grid) {
        this.run();
      }
    }, PROFILE_DELAY_MS);
  }

  /** Worker'a ortak yuku hazirlar. */
  payload(pixels, doc = this.editor.doc) {
    return {
      mapKey: doc.mapId, pixels, meta: doc.meta, width: doc.grid.width, height: doc.grid.height,
      profile: this.profileCard.profile, params: this.params,
    };
  }

  /**
   * Baseline (gerekirse) ve raporu hesaplatir; sonucu ekrana yansitir. Hesap sirasinda
   * baska bir haritaya gecilirse sonuc yine hesaplanan belgenin durumuna yazilir, ekrana
   * yalniz o belge hala etkinse yansir.
   */
  async run() {
    clearTimeout(this.timer);
    const doc = this.editor.doc;
    const state = this.state;
    const isCurrent = () => this.editor.doc === doc;
    const reason = this.unavailableReason();
    if (reason) {
      this.reportCard.setState(`Analiz kapalı: ${reason}.`);
      this.reportCard.setReport(null, false);
      this.overlay.setData({ overlay: null, diff: null, cost: null });
      return;
    }
    const profileKey = JSON.stringify(this.profileCard.raw);
    const needsBaseline = state.baselineProfileKey !== profileKey;
    const version = state.editVersion;
    this.reportCard.setState('Hesaplanıyor…');
    const started = performance.now();
    try {
      if (needsBaseline) {
        state.baselineProfileKey = profileKey;
        await this.runner.latest(`${doc.mapId}:baseline`, 'baseline',
          () => this.payload(state.basePixels.slice(), doc));
      }
      let payloadVersion = version;
      const result = await this.runner.latest(`${doc.mapId}:report`, 'report', () => {
        payloadVersion = state.editVersion;
        return this.payload(doc.grid.data.slice(), doc);
      });
      if (!result) {
        return;
      }
      state.result = { ...result, version: payloadVersion };
      if (!isCurrent()) {
        return;
      }
      this.overlay.setData(result);
      const fresh = payloadVersion === state.editVersion;
      this.reportCard.setReport(result.report, !fresh);
      this.reportCard.setState(`${fresh ? 'Güncel' : 'Eski (yeni düzenleme var)'} · ${(performance.now() - started).toFixed(0)} ms`);
    } catch (error) {
      state.baselineProfileKey = null;
      if (isCurrent()) {
        this.reportCard.setState(`Analiz hatası: ${error.message}`);
      }
    }
  }

  /** Kayit icin son raporun durumunu ve kullaniciya gosterilecek ozeti verir. */
  gateInfo() {
    const reason = this.unavailableReason();
    const available = reason === null;
    const fresh = Boolean(this.result) && this.result.version === this.editVersion;
    const report = available && this.result ? this.result.report : null;
    let text = `Analiz yapılamadı (${reason}); kayıt raporsuz yapılacak.`;
    if (report) {
      const issues = report.items.filter((item) => item.level !== 'info').map((item) => `• ${item.text}`);
      text = `Rapor ${fresh ? 'güncel' : 'ESKİ'}: ${{ red: 'KIRMIZI', yellow: 'SARI', ok: 'TEMİZ' }[report.level]}`
        + (issues.length ? `\n${issues.join('\n')}` : '');
    }
    return { available, fresh, report, red: Boolean(report && report.red), text };
  }

  /** Rapor eskiyse (veya yoksa) yeniden hesaplatir ve bitmesini bekler. */
  async ensureFresh() {
    for (let attempt = 0; attempt < 3; attempt++) {
      const gate = this.gateInfo();
      if (!gate.available || gate.fresh) {
        return;
      }
      await this.run();
    }
  }

  /** edits.json icin kayit: profil, parametreler, uygulanan filtreler, rapor ve onay. */
  buildEdits(approvedRed) {
    const gate = this.gateInfo();
    const { operations } = this.editor.collectOperations();
    const profile = this.profileCard.profile;
    return {
      base_revision: this.editor.baseRevision,
      profile: {
        raw: profile.raw,
        derived: {
          inscribed_radius_m: profile.inscribed_radius_m,
          circumscribed_radius_m: profile.circumscribed_radius_m,
          robot_min_width_m: profile.robot_min_width_m,
          unknown_is_obstacle: profile.unknown_is_obstacle,
        },
      },
      step_params: Object.fromEntries(this.cards.map((card) => [card.step.id, { ...card.params }])),
      filters: operations.filter((op) => op && (op.type === 'filter' || op.type === 'virtual_wall')),
      report: gate.report,
      report_fresh: gate.fresh,
      approved_red: Boolean(approvedRed),
      protected_cells: this.protect ? this.protect.reduce((sum, value) => sum + value, 0) : 0,
    };
  }

  // ---- Koruma maskesi, tohumlar ----------------------------------------------------

  /** Koruma maskesini (yoksa olusturarak) verir. */
  protectMask() {
    if (!this.protect) {
      const { grid } = this.editor;
      this.protect = new Uint8Array(grid.width * grid.height);
    }
    return this.protect;
  }

  /** Koruma fircasi bir iz biraktiktan sonra katmani yeniler. */
  onProtectChanged() {
    this.overlay.setProtect(this.protect);
  }

  /** Tohum veya dis nokta listesi degisti: isaretleri yeniler. */
  onPointsChanged() {
    this.updateMarks();
  }

  /** Sizinti yolu, acik kenarlar ve tohum isaretlerini katmana yazar. */
  updateMarks() {
    const marks = [
      { indices: this.seeds, color: MARK_COLORS.seed, radius: 2 },
      { indices: this.outsideSeeds, color: MARK_COLORS.outside, radius: 2 },
    ];
    const extras = this.cards.find((card) => card.step.id === 'f4').extras;
    if (extras.leakPath) {
      marks.push({ indices: extras.leakPath, color: MARK_COLORS.leak, radius: 1 });
    }
    for (const edge of extras.openEdges ?? []) {
      marks.push({ indices: edge.indices, color: MARK_COLORS.edge, radius: 0 });
    }
    this.overlay.setMarks(marks);
  }

  // ---- Aday adimlari ----------------------------------------------------------------

  /** Karttaki adayi isteyip worker'dan alir. */
  async findCandidates(card) {
    const { grid, view } = this.editor;
    if (!grid || !view.meta || view.meta.mode !== 'trinary' || !hasCanonicalValues(view.meta)) {
      card.setStatus('Harita trinary değil; filtreler kapalı.');
      return;
    }
    if (card.step.needsProfile && !this.profileCard.profile.can_reach) {
      card.setStatus('Önce robot profilini doldur.');
      return;
    }
    const version = this.editVersion;
    card.setStatus('Hesaplanıyor…');
    try {
      const result = await this.runner.request('candidates', {
        ...this.payload(grid.data.slice()),
        step: card.step.id,
        params: card.params,
        protect: this.protect ? this.protect.slice() : null,
        seeds: [...this.seeds],
        outsideSeeds: [...this.outsideSeeds],
      });
      if (version !== this.editVersion) {
        card.setStatus('Harita değişti; yeniden bul.');
        return;
      }
      card.setResult(result);
    } catch (error) {
      card.setStatus(`Hata: ${error.message}`);
    }
  }

  /** Adim kartinin adaylarini harita katmaninda gosterir. */
  showCandidates(card) {
    this.activeCard = card;
    this.overlay.setCandidates(card.candidates.map((candidate) => ({
      indices: candidate.indices, category: candidate.category, selected: card.selected.has(candidate.id),
    })));
    this.updateMarks();
  }

  /** Adayi ekranin ortasina getirir. */
  focusCandidate(candidate) {
    const { view } = this.editor;
    const box = candidate.bbox;
    const { width, height } = view.viewportSize();
    view.scale = Math.max(view.scale, 8);
    view.placeCell((box.x0 + box.x1 + 1) / 2, (box.y0 + box.y1 + 1) / 2, width / 2, height / 2);
  }

  /**
   * Secili adaylari haritaya yazar. Her aday ayri bir geri alma adimi olur (cok aday varsa
   * en fazla MAX_APPLY_STEPS adimda gruplanir); Ctrl+Z bir adayi geri alir. Liste, harita
   * degisince onEdited ile kendiliginden yenilenir.
   */
  applyCard(card) {
    const picked = card.selectedCandidates();
    if (picked.length === 0) {
      return;
    }
    const { grid, view } = this.editor;
    const values = representativeValues(grid.data, labelsFromPixels(grid.data, view.meta));
    const rejected = card.candidates.filter((c) => !card.selected.has(c.id)).map((c) => c.id);
    const groupSize = Math.max(1, Math.ceil(picked.length / MAX_APPLY_STEPS));
    let steps = 0;
    for (let start = 0; start < picked.length; start += groupSize) {
      const group = picked.slice(start, start + groupSize);
      const recorder = this.editor.beginEdit();
      for (const candidate of group) {
        candidate.indices.forEach((index, k) => {
          const x = index % grid.width;
          recorder.set(x, (index - x) / grid.width, values[candidate.newLabels[k]]);
        });
      }
      this.editor.commit(recorder, {
        type: 'filter', step: card.step.id, params: { ...card.params },
        accepted: group.map((c) => c.id), rejected: start === 0 ? rejected : [],
      });
      steps += 1;
    }
    this.toast(`${picked.length} aday uygulandı (${steps} geri alma adımı).`, 'success');
  }

  // ---- Sanal duvar ------------------------------------------------------------------

  /** Iki tiklamadan sanal duvar plani cikarir ve kullaniciya onaylatir. */
  async proposeWall(from, to) {
    const { grid, view } = this.editor;
    const labels = labelsFromPixels(grid.data, view.meta);
    const plan = planVirtualWall({
      labels, width: grid.width, height: grid.height, resolution: view.meta.resolution,
      profile: this.profileCard.profile, from, to,
    });
    if (plan.cells.length === 0) {
      this.toast('Bu çizgide çizilecek açık hücre yok (zaten dolu).', 'warning');
      return;
    }
    const choice = await this.askWallTarget(plan);
    if (choice === 'map') {
      this.writeWallToMap(plan, from, to);
    } else if (choice === 'keepout') {
      this.writeWallToKeepout(plan);
    }
  }

  /** Sanal duvar diyalogunu gosterir; map, keepout veya null dondurur. */
  askWallTarget(plan) {
    const dialog = document.getElementById('wall-dialog');
    const door = document.getElementById('wall-door');
    document.getElementById('wall-summary').textContent = `Açık çizgi uzunluğu ${plan.openLengthM.toFixed(2)} m, `
      + `${plan.cells.length} hücre. Uçlar duvara ${plan.snapped.every(Boolean) ? 'yapıştı' : 'yapışmadı (en az biri)'}.`;
    door.hidden = !plan.warnDoor;
    door.textContent = plan.warnDoor ? 'Bu bir kapı olabilir: kapatılan açıklık robotun geçebileceği genişlikte. '
      + 'Kapatma erişim kaybına yol açarsa rapor kırmızı uyarır.' : '';
    dialog.returnValue = '';
    dialog.showModal();
    return new Promise((resolve) => {
      dialog.addEventListener('close', () => {
        resolve(['map', 'keepout'].includes(dialog.returnValue) ? dialog.returnValue : null);
      }, { once: true });
    });
  }

  /** Sanal duvari harita hucrelerine (dolu) yazar. */
  writeWallToMap(plan, from, to) {
    const { grid, view } = this.editor;
    const values = representativeValues(grid.data, labelsFromPixels(grid.data, view.meta));
    const recorder = this.editor.beginEdit();
    for (const index of plan.cells) {
      const x = index % grid.width;
      recorder.set(x, (index - x) / grid.width, values[L_OCC]);
    }
    this.editor.commit(recorder, {
      type: 'virtual_wall', target: 'map', from, to, cells: plan.cells.length, warn_door: plan.warnDoor,
    });
  }

  /** Sanal duvari purpose=keepout olan katmana ince bir bolge olarak ekler (haritaya dokunmaz). */
  writeWallToKeepout(plan) {
    const { view } = this.editor;
    const layer = this.editor.zones.layers.find((item) => item.properties && item.properties.purpose === 'keepout');
    if (!layer) {
      this.toast('purpose: keepout olan bir bölge katmanı yok. Bölge kipinde “Girilmez” şablonuyla bir katman aç.', 'error');
      return;
    }
    const [x0, y0] = plan.start;
    const [x1, y1] = plan.end;
    const length = Math.hypot(x1 - x0, y1 - y0) || 1;
    const nx = -(y1 - y0) / length;
    const ny = (x1 - x0) / length;
    const corners = [[x0 + 0.5 + nx, y0 + 0.5 + ny], [x1 + 0.5 + nx, y1 + 0.5 + ny],
      [x1 + 0.5 - nx, y1 + 0.5 - ny], [x0 + 0.5 - nx, y0 + 0.5 - ny]];
    const polygon = corners.map(([cx, cy]) => {
      const world = view.cellToWorld(cx, cy);
      return [Math.round(world.x * 1e4) / 1e4, Math.round(world.y * 1e4) / 1e4];
    });
    const zoneId = makeZoneId(layer);
    this.editor.changeZones((zones) => findLayer(zones, layer.id).zones.push(
      { id: zoneId, name: 'sanal duvar', polygon, properties: {} }),
    { tool: 'virtual_wall_keepout', layer: layer.id, zone: zoneId });
    this.toast('Sanal duvar keepout bölgesi olarak eklendi (harita hücreleri değişmedi).', 'success');
  }
}

// Belge basina tutulan alanlar etkin belgenin analiz durumuna yonlenir.
for (const name of Object.keys(createAnalysisState())) {
  Object.defineProperty(AnalysisPanel.prototype, name, {
    get() {
      return this.state[name];
    },
    set(value) {
      this.state[name] = value;
    },
    configurable: true,
  });
}
