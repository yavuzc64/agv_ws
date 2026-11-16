// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Referans haritayi etkin haritaya hizalama araci (Ust uste panelinden acilir).
 * Surukle: referansi kaydirir; Q/W: gorunum merkezi etrafinda doner (Shift: ince);
 * P: nokta cifti kipi (referanstaki bir detaya tikla, sonra olmasi gereken yere tikla;
 * 1 cift oteler, 2+ cift ayrica doner), Enter: ciftleri uygular; Esc: cikar.
 * Hicbir sey haritalara yazilmaz; yalniz hizalama donusumu degisir (Kaydet ile saklanir).
 */

import { poseAbout } from '../selection.mjs';
import { snapPoint } from '../snap.mjs';
import { Tool } from '../tools.mjs';
import { composeTransforms, fromPointPairs } from '../transform2d.mjs';

/** Q/W donme adimlari [derece]. */
const ROTATE_STEP_DEG = 0.5;
const ROTATE_FINE_STEP_DEG = 0.1;

/** Referans hizalama araci. */
export class RefAlignTool extends Tool {
  /** Bos durumla baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'move';
    this.drag = null;
    this.pairMode = false;
    this.points = [];
  }

  /** Aktif karsilastirma denetleyicisi. */
  get compare() {
    return this.editor.compare;
  }

  /** Referans yokken aracin anlami olmaz; kullaniciya soylenir. */
  activate() {
    if (!this.compare.refId) {
      this.compare.toast('Önce panelden bir referans harita seç.', 'warning');
      // Arac secimi bitmeden geri donulmesin diye bir sonraki turda yapilir.
      queueMicrotask(() => this.editor.selectPreviousTool());
    }
  }

  /** Yarim isi birakir. */
  cancel() {
    this.drag = null;
    this.points = [];
    this.editor.requestRender();
  }

  /** Surukleme veya nokta cifti noktasi baslatir. */
  onDown(cell) {
    const pose = this.compare.cellPose();
    if (!pose) {
      return;
    }
    if (this.pairMode) {
      const snapped = snapPoint(this.editor.grid, cell.point, { mode: 'auto' });
      this.points.push({ x: snapped.x, y: snapped.y });
      this.editor.requestRender();
      return;
    }
    this.drag = { origin: cell.point, pose };
  }

  /** Surukleme: referans, etkin hucre cercevesinde kayar. */
  onMove(cell) {
    if (!this.drag) {
      return;
    }
    const { origin, pose } = this.drag;
    this.compare.setCellPose({ ...pose, tx: pose.tx + (cell.point.x - origin.x), ty: pose.ty + (cell.point.y - origin.y) });
  }

  /** Surukleme biter. */
  onUp() {
    this.drag = null;
  }

  /** Nokta cifti ciftlerini (gorulen -> olmasi gereken) uygular. */
  applyPairs() {
    const observed = this.points.filter((_, k) => k % 2 === 0);
    const desired = this.points.filter((_, k) => k % 2 === 1);
    const count = Math.min(observed.length, desired.length);
    if (count === 0) {
      return;
    }
    const pose = this.compare.cellPose();
    let correction;
    if (count === 1) {
      correction = { tx: desired[0].x - observed[0].x, ty: desired[0].y - observed[0].y, theta: 0 };
    } else {
      correction = fromPointPairs(observed.slice(0, count), desired.slice(0, count)).transform;
    }
    this.compare.setCellPose(composeTransforms(correction, pose), 'point_pairs');
    this.points = [];
    this.editor.requestRender();
  }

  /** Klavye: P, Enter, Esc, Q/W. */
  onKey(event) {
    if (event.code === 'KeyP') {
      this.pairMode = !this.pairMode;
      this.points = [];
      this.compare.toast(this.pairMode ? 'Nokta çifti: referanstaki detaya, sonra olması gereken yere tıkla; Enter uygular.' : 'Sürükleme kipi.', 'info');
      this.editor.requestRender();
      return true;
    }
    if (event.key === 'Enter') {
      this.applyPairs();
      return true;
    }
    if (event.key === 'Escape') {
      if (this.points.length > 0) {
        this.points = [];
        this.editor.requestRender();
      } else {
        this.editor.selectPreviousTool();
      }
      return true;
    }
    if (event.code === 'KeyQ' || event.code === 'KeyW') {
      const pose = this.compare.cellPose();
      if (!pose) {
        return true;
      }
      const step = ((event.shiftKey ? ROTATE_FINE_STEP_DEG : ROTATE_STEP_DEG) * Math.PI) / 180 * (event.code === 'KeyQ' ? -1 : 1);
      const { view } = this.editor;
      const { width, height } = view.viewportSize();
      const pivot = view.screenToCell(width / 2, height / 2);
      this.compare.setCellPose(composeTransforms(poseAbout([pivot.x, pivot.y], 0, 0, step), pose));
      return true;
    }
    return false;
  }

  /** Nokta ciftlerini cizer. */
  drawOverlay(ctx, view) {
    if (this.points.length === 0) {
      return false;
    }
    ctx.font = '12px system-ui, sans-serif';
    this.points.forEach((point, k) => {
      const p = view.cellToScreen(point.x, point.y);
      ctx.fillStyle = k % 2 === 0 ? '#ec4899' : '#34d399';
      ctx.beginPath();
      ctx.arc(p.x, p.y, 4, 0, 2 * Math.PI);
      ctx.fill();
      ctx.fillText(`${k % 2 === 0 ? 'G' : 'H'}${Math.floor(k / 2) + 1}`, p.x + 7, p.y - 7);
    });
    return true;
  }

  /** Ipucu. */
  hint() {
    return 'Sürükle: referansı kaydır. Q/W: döndür (Shift: ince). P: nokta çifti kipi. Esc: çık.';
  }
}
