// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Referans haritayi etkin haritaya hizalama araci (Ust uste panelinden acilir).
 * Sol surukle: referansi kaydirir; sag surukle: referansi doner (pivot: referansin merkezi,
 * Alt+sol tik ile istenen noktaya sabitlenir; Shift: 10 kat ince); Alt+tekerlek: 0.5 derece
 * adimla doner; Q/W: gorunum merkezi etrafinda doner (Shift: ince);
 * P: nokta cifti kipi (referanstaki bir detaya tikla, sonra olmasi gereken yere tikla;
 * 1 cift oteler, 2+ cift ayrica doner), Enter: ciftleri uygular; Esc: cikar.
 * Hicbir sey haritalara yazilmaz; yalniz hizalama donusumu degisir (Kaydet ile saklanir).
 */

import { poseAbout } from '../selection.mjs';
import { snapPoint } from '../snap.mjs';
import { Tool } from '../tools.mjs';
import { applyTransform, composeTransforms, fromPointPairs } from '../transform2d.mjs';

/** Q/W donme adimlari [derece]. */
const ROTATE_STEP_DEG = 0.5;
const ROTATE_FINE_STEP_DEG = 0.1;
/** Sag surukleme sirasinda Shift ile donme duyarliligi carpani. */
const FINE_DRAG_FACTOR = 0.1;
/** Pivot artisinin yarim boyu [ekran pikseli]. */
const PIVOT_ARM_PX = 9;

/** Referans hizalama araci. */
export class RefAlignTool extends Tool {
  /** Bos durumla baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'move';
    this.acceptsRightClick = true;
    this.drag = null;
    this.spin = null;
    this.fixedPivot = null;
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
    this.spin = null;
    this.points = [];
    this.editor.requestRender();
  }

  /** Surukleme veya nokta cifti noktasi baslatir. */
  onDown(cell, args) {
    const pose = this.compare.cellPose();
    if (!pose) {
      return;
    }
    if (args.button === 2) {
      this.compare.checkpoint();
      this.startSpin(cell.point, pose);
      return;
    }
    if (args.alt) {
      this.fixedPivot = { x: cell.point.x, y: cell.point.y };
      this.editor.requestRender();
      return;
    }
    if (this.pairMode) {
      const snapped = snapPoint(this.editor.grid, cell.point, { mode: 'auto' });
      this.points.push({ x: snapped.x, y: snapped.y });
      this.editor.requestRender();
      return;
    }
    this.compare.checkpoint();
    this.drag = { origin: cell.point, pose };
  }

  /** Sabit pivot yoksa referansin merkezi (etkin hucre cercevesinde). */
  pivotPoint(pose) {
    if (this.fixedPivot) {
      return this.fixedPivot;
    }
    const { grid } = this.compare.refDoc();
    return applyTransform(pose, grid.width / 2, grid.height / 2);
  }

  /** Sag tikla donme surusunu baslatir. */
  startSpin(point, pose) {
    const pivot = this.pivotPoint(pose);
    this.spin = { pivot, pose, startAngle: Math.atan2(point.y - pivot.y, point.x - pivot.x), deltaRad: 0 };
    this.editor.requestRender();
  }

  /** Surukleme: referans kayar (sol) veya pivot etrafinda doner (sag). */
  onMove(cell, args) {
    if (this.spin) {
      const { pivot, pose, startAngle } = this.spin;
      const angle = Math.atan2(cell.point.y - pivot.y, cell.point.x - pivot.x);
      let delta = Math.atan2(Math.sin(angle - startAngle), Math.cos(angle - startAngle));
      delta *= args?.shift ? FINE_DRAG_FACTOR : 1;
      this.spin.deltaRad = delta;
      this.compare.setCellPose(composeTransforms(poseAbout([pivot.x, pivot.y], 0, 0, delta), pose));
      return;
    }
    if (!this.drag) {
      return;
    }
    const { origin, pose } = this.drag;
    this.compare.setCellPose({ ...pose, tx: pose.tx + (cell.point.x - origin.x), ty: pose.ty + (cell.point.y - origin.y) });
  }

  /** Surukleme biter. */
  onUp() {
    this.drag = null;
    this.spin = null;
    this.editor.requestRender();
  }

  /** Alt+tekerlek: referansi pivot etrafinda 0.5 derece adimla doner (Shift: 0.1). */
  onAltWheel(deltaY, shift) {
    const pose = this.compare.cellPose();
    if (!pose) {
      return;
    }
    const pivot = this.pivotPoint(pose);
    this.compare.checkpoint();
    const step = (((shift ? ROTATE_FINE_STEP_DEG : ROTATE_STEP_DEG) * Math.PI) / 180) * (deltaY > 0 ? 1 : -1);
    this.compare.setCellPose(composeTransforms(poseAbout([pivot.x, pivot.y], 0, 0, step), pose));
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
    this.compare.checkpoint();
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
      if (this.points.length > 0 || this.fixedPivot) {
        this.points = [];
        this.fixedPivot = null;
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
      this.compare.checkpoint();
      const step = ((event.shiftKey ? ROTATE_FINE_STEP_DEG : ROTATE_STEP_DEG) * Math.PI) / 180 * (event.code === 'KeyQ' ? -1 : 1);
      const { view } = this.editor;
      const { width, height } = view.viewportSize();
      const pivot = view.screenToCell(width / 2, height / 2);
      this.compare.setCellPose(composeTransforms(poseAbout([pivot.x, pivot.y], 0, 0, step), pose));
      return true;
    }
    return false;
  }

  /** Ctrl+Z: son hizalama adimini geri alir (harita gecmisine dokunmaz). */
  undo() {
    this.compare.undoAlign();
  }

  /** Ctrl+Shift+Z / Ctrl+Y: hizalama adimini yineler. */
  redo() {
    this.compare.redoAlign();
  }

  /** Nokta ciftlerini cizer. */
  drawOverlay(ctx, view) {
    const showPivot = this.spin || this.fixedPivot;
    if (this.points.length === 0 && !showPivot) {
      return false;
    }
    ctx.font = '12px system-ui, sans-serif';
    if (showPivot) {
      this.drawPivot(ctx, view);
    }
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

  /** Pivot artisini ve donme surulurken anlik acıyı cizer. */
  drawPivot(ctx, view) {
    const pivot = this.spin ? this.spin.pivot : this.fixedPivot;
    const p = view.cellToScreen(pivot.x, pivot.y);
    ctx.strokeStyle = '#fbbf24';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(p.x - PIVOT_ARM_PX, p.y);
    ctx.lineTo(p.x + PIVOT_ARM_PX, p.y);
    ctx.moveTo(p.x, p.y - PIVOT_ARM_PX);
    ctx.lineTo(p.x, p.y + PIVOT_ARM_PX);
    ctx.stroke();
    if (this.spin) {
      ctx.fillStyle = '#fbbf24';
      ctx.fillText(`${((this.spin.deltaRad * 180) / Math.PI).toFixed(2)}°`, p.x + 12, p.y - 12);
    }
  }

  /** Ipucu. */
  hint() {
    return 'Sol sürükle: kaydır. Sağ sürükle: döndür (Shift: ince; Alt+sol tık: pivot seç). Alt+tekerlek: 0.5° döndür. Q/W: döndür. P: nokta çifti. Esc: çık.';
  }
}
