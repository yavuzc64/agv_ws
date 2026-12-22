// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Nokta araci: bos yere tikla = yeni nokta (basili surukle = yon), noktayi surukle = tasi,
 * secili noktanin ok ucunu surukle = dondur, sag tik veya Delete = sil, Esc = secimi kaldir.
 * Surukleme sirasinda belge degismez; birakinca tek bir geri alinabilir islem yazilir.
 */

import { Tool } from '../tools.mjs';
import { hitTestWaypoint, normalizeAngle, waypointPose } from '../waypoints.mjs';
import { HANDLE_RADIUS_PX, MARKER_RADIUS_PX } from './waypoint_panel.mjs';

/** Surukleme bu kadar piksel gecmeden yon degismez (tek tik yon 0 birakir). */
const YAW_DRAG_THRESHOLD_PX = 6;
/** Shift ile yon bu adimin katina yuvarlanir [rad] (15 derece). */
const YAW_SNAP_RAD = Math.PI / 12;

/** Nokta ekleme ve duzenleme araci. */
export class WaypointTool extends Tool {
  /** Bos durumla baslar. */
  constructor(editor) {
    super(editor);
    this.cursor = 'crosshair';
    this.acceptsRightClick = true;
    this.drag = null;
  }

  /** Denetleyici (editor.waypointController). */
  get controller() {
    return this.editor.waypointController;
  }

  /** Imlecin dunya (map cercevesi, metre) konumu. */
  worldOf(cell) {
    return this.editor.view.cellToWorld(cell.point.x, cell.point.y);
  }

  /** Secili noktanin ok ucu tutamagi ekran noktasindaysa true. */
  onHandle(screenX, screenY) {
    const selected = this.controller.selected();
    if (!selected) {
      return false;
    }
    const tip = this.controller.tip(waypointPose(selected));
    return Math.hypot(tip.x - screenX, tip.y - screenY) <= HANDLE_RADIUS_PX;
  }

  /** Imleclerin altindaki nokta; yoksa null. */
  pick(screenX, screenY) {
    return hitTestWaypoint(this.controller.document, (waypoint) => this.controller.project(waypoint),
      screenX, screenY, MARKER_RADIUS_PX + 3);
  }

  /** Tutamak, nokta veya bos yer: dondur, tasi ya da yeni nokta baslat; sag tik siler. */
  onDown(cell, args) {
    const hit = this.pick(args.screenX, args.screenY);
    if (args.button === 2) {
      if (hit) {
        this.controller.remove(hit.id);
      }
      return;
    }
    const world = this.worldOf(cell);
    if (this.onHandle(args.screenX, args.screenY)) {
      const selected = this.controller.selected();
      this.drag = { mode: 'rotate', id: selected.id, pose: waypointPose(selected), moved: false, screen: args };
      return;
    }
    if (hit) {
      this.controller.select(hit.id);
      this.drag = { mode: 'move', id: hit.id, pose: waypointPose(hit), start: world, moved: false, screen: args };
      return;
    }
    this.controller.select(null);
    this.drag = {
      mode: 'create', id: null, pose: { x: world.x, y: world.y, yaw: 0 }, start: world, moved: false, screen: args,
    };
    this.preview = { id: null, pose: this.drag.pose };
    this.editor.requestRender();
  }

  /** Surukleme onizlemesini gunceller. */
  onMove(cell, args) {
    const drag = this.drag;
    if (!drag) {
      return;
    }
    const world = this.worldOf(cell);
    const movedPx = Math.hypot(args.screenX - drag.screen.screenX, args.screenY - drag.screen.screenY);
    if (movedPx > YAW_DRAG_THRESHOLD_PX) {
      drag.moved = true;
    }
    if (!drag.moved) {
      return;
    }
    let pose = drag.pose;
    if (drag.mode === 'move') {
      pose = { ...drag.pose, x: drag.pose.x + (world.x - drag.start.x), y: drag.pose.y + (world.y - drag.start.y) };
    } else {
      const base = drag.mode === 'create' ? drag.start : drag.pose;
      pose = { ...drag.pose, x: base.x, y: base.y, yaw: this.yawToward(base, world, args.shift) };
    }
    drag.preview = pose;
    this.preview = { id: drag.id, pose };
    this.editor.requestRender();
  }

  /** Bir noktadan hedefe bakan yon [rad]; Shift 15 derecelik adima yuvarlar. */
  yawToward(from, to, snap) {
    const yaw = Math.atan2(to.y - from.y, to.x - from.x);
    return normalizeAngle(snap ? Math.round(yaw / YAW_SNAP_RAD) * YAW_SNAP_RAD : yaw);
  }

  /** Birakinca islemi tek girdi olarak yazar. */
  onUp() {
    const drag = this.drag;
    this.drag = null;
    this.preview = null;
    if (!drag) {
      return;
    }
    if (drag.mode === 'create') {
      this.controller.add(drag.preview ?? drag.pose);
    } else if (drag.moved && drag.preview) {
      this.controller.move(drag.id, drag.preview, drag.mode === 'rotate' ? 'waypoint-rotate' : 'waypoint-move');
    }
    this.editor.requestRender();
  }

  /** Delete/Backspace secili noktayi siler; Esc secimi kaldirir. */
  onKey(event) {
    if (!this.controller.selectedId) {
      return false;
    }
    if (event.key === 'Delete' || event.key === 'Backspace') {
      this.controller.remove(this.controller.selectedId);
      return true;
    }
    if (event.key === 'Escape') {
      this.cancel();
      this.controller.select(null);
      return true;
    }
    return false;
  }

  /** Yarim suruklemeyi birakir. */
  cancel() {
    this.drag = null;
    this.preview = null;
    this.editor.requestRender();
  }

  /** Surukleme onizlemesi dahil tum noktalari cizer. */
  drawOverlay() {
    return false;
  }

  /** Ipucu. */
  hint() {
    if (this.controller?.newType === 'elevator') {
      return 'Asansör: kabin ortasına tıkla, basılı sürükleyerek A kapısından içeri bakan yönü ver. Kapı önü noktaları kendiliğinden kurulur.';
    }
    return 'Tık: nokta ekle (basılı sürükle: yön). Noktayı sürükle: taşı. Ok ucunu sürükle: döndür (Shift: 15°). Sağ tık / Delete: sil.';
  }
}
