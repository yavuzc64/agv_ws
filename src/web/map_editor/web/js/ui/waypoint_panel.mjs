// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Nokta listesi denetleyicisi: ekleme/silme/duzenleme, secim, geri alinabilir gecmis girdisi,
 * sag panel (liste + secili nokta duzenleyicisi) ve haritada cizim. Belge editor.waypoints'te
 * durur (etkin haritanin belgesi); degisiklikler editor gecmisine {kind: 'waypoints'} girdisi olur.
 */

import {
  buildElevatorPoints, DEFAULT_DEPTH_M, DEFAULT_FRONT_DISTANCE_M, ELEVATOR_KINDS, isBuiltElevatorPoint,
} from '../elevator_build.mjs';
import {
  cloneWaypoints, createWaypoint, ELEVATOR_ROLES, elevatorChains, elevatorInfo, findWaypoint,
  isValidWaypointId, makeWaypointId, normalizeAngle, setElevatorInfo, setWaypointPose,
  WAYPOINT_TYPES, waypointPose,
} from '../waypoints.mjs';
import { h } from './dom.mjs';

/** Asansor kimligi her zaman bu onek ve bir sayidir (asansor1, asansor2, ...). */
const ELEVATOR_ID_PREFIX = 'asansor';

/** 'asansor3' -> '3'; bu bicimde degilse ''. */
function elevatorNumber(elevatorId) {
  const match = /^asansor(\d+)$/.exec(elevatorId);
  return match ? String(Number(match[1])) : '';
}

/** Kimlikten oge bulur. */
const $ = (id) => document.getElementById(id);

/** Noktanin grup adi (yoksa asansor noktasi "Asansör N" grubundadir); grupsuz ise ''. */
function groupOf(waypoint) {
  const group = waypoint.properties?.group;
  if (typeof group === 'string' && group !== '') {
    return group;
  }
  const info = elevatorInfo(waypoint);
  return info ? `Asansör ${elevatorNumber(info.elevator) || info.elevator}` : '';
}

/** Nokta isaretinin yaricapi [ekran pikseli]. */
export const MARKER_RADIUS_PX = 8;
/** Yon okunun uzunlugu [ekran pikseli]. */
export const ARROW_LENGTH_PX = 28;
/** Ok ucu tutamaginin isabet yaricapi [ekran pikseli]. */
export const HANDLE_RADIUS_PX = 8;
/** Konum alanlarinin gosterim basamagi [m]. */
const POSITION_DECIMALS = 3;
/** Yon alaninin gosterim basamagi [derece]. */
const YAW_DECIMALS = 1;
/** Asansor rota cizgisinin rengi. */
const ELEVATOR_ROUTE_COLOR = '#f59e0b';

/** Nokta listesi ve duzenleyicisi. */
export class WaypointController {
  /** Panel olaylarini baglar. */
  constructor(editor, toast) {
    this.editor = editor;
    this.toast = toast;
    this.selectedId = null;
    this.newType = 'goal';
    this.collapsed = new Set();
    this.initElevatorForm();
    for (const id of ['wp-filter', 'wp-filter-type']) {
      $(id).addEventListener('input', () => this.render());
    }
    for (const button of document.querySelectorAll('#wp-type-picker button')) {
      button.addEventListener('click', () => {
        this.newType = button.dataset.type;
        this.render();
      });
    }
    for (const id of ['wp-id', 'wp-name', 'wp-type', 'wp-x', 'wp-y', 'wp-yaw', 'wp-elev', 'wp-role',
      'wp-order', 'wp-door', 'wp-group']) {
      $(id).addEventListener('change', () => this.applyEditor());
    }
    $('wp-delete').addEventListener('click', () => this.remove(this.selectedId));
  }

  /** Etkin belgenin nokta listesi. */
  get document() {
    return this.editor.waypoints;
  }

  /** Secili nokta; yoksa null. */
  selected() {
    return this.selectedId ? findWaypoint(this.document, this.selectedId) : null;
  }

  /** Secimi degistirir (null kaldirir). */
  select(id) {
    this.selectedId = id;
    this.render();
    this.editor.requestRender();
  }

  /**
   * Nokta belgesini degistirir ve tek bir geri alinabilir islem olarak kaydeder.
   * Oncesi ve sonrasi belge kopyasi gecmise girer.
   */
  change(mutate, operation, mirror = null) {
    const before = cloneWaypoints(this.document);
    const { compare } = this.editor;
    const link = mirror ? compare.mirrorLink() : null;
    mutate(this.document);
    this.editor.history.push({
      kind: 'waypoints', before, after: cloneWaypoints(this.document), operation, bounds: null,
      ...(link ? { link } : {}),
    });
    if (link) {
      const waypoint = mirror.id ? findWaypoint(this.document, mirror.id) : null;
      compare.mirrorWaypoint(link, { oldId: mirror.oldId, waypoint }, operation);
    }
    this.editor.changeCounter += 1;
    this.changed();
    this.editor.updateEditState();
  }

  /** Belge veya secim degisince paneli ve haritayi yeniler. */
  changed() {
    if (this.selectedId && !this.selected()) {
      this.selectedId = null;
    }
    this.render();
    this.editor.requestRender();
  }

  /** Yeni nokta ekler ve secer; x, y metre, yaw radyan. */
  add({ x, y, yaw }) {
    if (this.newType === 'elevator') {
      this.addElevator({ x, y, yaw });
      return;
    }
    const id = makeWaypointId(this.document, this.newType);
    this.change((document) => document.waypoints.push(
      createWaypoint({ id, type: this.newType, x, y, yaw })), { tool: 'waypoint-add', id },
    { oldId: id, id });
    this.select(id);
  }


  /** Asansor formunun secenekleri ve varsayilanlari. */
  initElevatorForm() {
    $('el-kind').replaceChildren(...Object.entries(ELEVATOR_KINDS).map(
      ([value, kind]) => h('option', { value, text: kind.label })));
    $('el-depth').value = String(DEFAULT_DEPTH_M);
    $('el-front').value = String(DEFAULT_FRONT_DISTANCE_M);
    $('el-number').value = '';
  }

  /** Asansor formundaki degerleri okur; gecersizse uyarir ve null verir. */
  readElevatorForm() {
    const number = Number($('el-number').value);
    const depth = Number($('el-depth').value);
    const frontDistance = Number($('el-front').value);
    if ($('el-number').value.trim() === '') {
      this.toast('Önce asansör numarasını yazın (kendiliğinden numara verilmez).', 'warning');
      return null;
    }
    if (!Number.isInteger(number) || number < 1 || !(depth > 0.5) || !(frontDistance > 0.2)) {
      this.toast('Asansör no tam sayı, derinlik 0,5 m üstü, ön mesafe 0,2 m üstü olmalı.', 'warning');
      return null;
    }
    return { number, kind: $('el-kind').value, depth, frontDistance };
  }

  /**
   * Kabin ortasindan asansorun noktalarini kurar. Ayni numarali asansorun onceki kabin ve on
   * noktalari degisir (oda noktalari kalir); tek geri alinabilir islemdir.
   */
  addElevator(cabin) {
    const params = this.readElevatorForm();
    if (!params) {
      return;
    }
    const existing = this.document.waypoints.filter(
      (waypoint) => isBuiltElevatorPoint(waypoint, params.number));
    if (existing.length > 0 && !window.confirm(
      `Asansör ${params.number} için ${existing.length} kabin/ön noktası zaten var; değiştirilsin mi?`)) {
      return;
    }
    const points = buildElevatorPoints({ ...params, cabin });
    this.change((document) => {
      document.waypoints = document.waypoints.filter(
        (waypoint) => !isBuiltElevatorPoint(waypoint, params.number));
      document.waypoints.push(...points);
    }, { tool: 'elevator-build', id: points[0].id }, null);
    $('el-number').value = '';
    this.select(points[0].id);
    this.toast(`Asansör ${params.number}: ${points.length} nokta kuruldu.`, 'info');
  }

  /** Noktanin konumunu ve yonunu degistirir. */
  move(id, pose, action) {
    if (!findWaypoint(this.document, id)) {
      return;
    }
    this.change((document) => setWaypointPose(findWaypoint(document, id), pose),
      { tool: action, id }, { oldId: id, id });
  }

  /** Noktayi siler. */
  remove(id) {
    if (!id || !findWaypoint(this.document, id)) {
      return;
    }
    this.change((document) => {
      document.waypoints = document.waypoints.filter((waypoint) => waypoint.id !== id);
    }, { tool: 'waypoint-delete', id }, { oldId: id, id: null });
  }

  /** Duzenleyici alanlarindaki degerleri secili noktaya uygular; gecersizse eski degeri geri yazar. */
  applyEditor() {
    const waypoint = this.selected();
    if (!waypoint) {
      return;
    }
    const id = $('wp-id').value.trim();
    const x = Number($('wp-x').value);
    const y = Number($('wp-y').value);
    const yawDeg = Number($('wp-yaw').value);
    const idTaken = id !== waypoint.id && findWaypoint(this.document, id);
    if (!isValidWaypointId(id) || idTaken || ![x, y, yawDeg].every(Number.isFinite)) {
      this.toast(idTaken ? 'Bu kimlik başka bir noktada kullanılıyor.'
        : 'Kimlik küçük harf, rakam ve _ içermeli; x, y, yön sayı olmalı.', 'warning');
      this.render();
      return;
    }
    const elevator = this.readElevator();
    if (!elevator) {
      this.render();
      return;
    }
    const oldId = waypoint.id;
    this.change((document) => {
      const target = findWaypoint(document, oldId);
      target.id = id;
      target.name = $('wp-name').value.trim();
      target.type = $('wp-type').value;
      setWaypointPose(target, { x, y, yaw: normalizeAngle((yawDeg * Math.PI) / 180) });
      setElevatorInfo(target, elevator);
      const group = $('wp-group').value.trim();
      target.properties = { ...target.properties };
      if (group) {
        target.properties.group = group;
      } else {
        delete target.properties.group;
      }
    }, { tool: 'waypoint-edit', id: oldId }, { oldId, id });
    this.selectedId = id;
    this.render();
  }

  /**
   * Asansor alanlarini okur ve denetler; gecersizse uyarir ve null verir. Gorev bos ise nokta
   * asansorle ilgisizdir (asansor no ve sira yok sayilir). Gorev secilince asansor no bossa son
   * kullanilan no (yoksa 1), ara rota sirasi bossa ayni asansorun siradaki bos numarasi yazilir.
   */
  readElevator() {
    const role = $('wp-role').value;
    if (!role) {
      return { elevator: '', role: '', order: null, door: 'a' };
    }
    const number = $('wp-elev').value === '' ? (this.lastElevatorNumber ?? 1)
      : Number($('wp-elev').value);
    if (!Number.isInteger(number) || number < 1) {
      this.toast('Asansör no 1, 2, 3 gibi bir tam sayı olmalı.', 'warning');
      return null;
    }
    const elevator = `${ELEVATOR_ID_PREFIX}${number}`;
    const door = role === 'cabin' ? 'a' : $('wp-door').value;
    const others = this.document.waypoints
      .filter((waypoint) => waypoint.id !== this.selectedId)
      .map((waypoint) => elevatorInfo(waypoint))
      .filter((info) => info && info.elevator === elevator
        && (role === 'cabin' ? info.role === 'cabin' : info.door === door));
    if (role !== 'route' && others.some((info) => info.role === role)) {
      this.toast(`Asansör ${number} için "${ELEVATOR_ROLES[role]}" zaten var; her görevden `
        + 'yalnız bir nokta olabilir (Ara rota hariç).', 'warning');
      return null;
    }
    let order = null;
    if (role === 'route') {
      const taken = others.filter((info) => info.role === 'route').map((info) => info.order);
      order = $('wp-order').value === '' ? Math.max(0, ...taken) + 1 : Number($('wp-order').value);
      if (!Number.isInteger(order) || order < 1) {
        this.toast('Sıra 1, 2, 3 gibi bir tam sayı olmalı.', 'warning');
        return null;
      }
      if (taken.includes(order)) {
        this.toast(`Asansör ${number} içinde ara rota sırası ${order} başka noktada var; `
          + `boş sıra: ${Math.max(0, ...taken) + 1}.`, 'warning');
        return null;
      }
    }
    this.lastElevatorNumber = number;
    return { elevator, role, order, door };
  }

  /** Liste ve secili nokta duzenleyicisini cizer. */
  render() {
    const { waypoints } = this.document;
    for (const button of document.querySelectorAll('#wp-type-picker button')) {
      button.classList.toggle('active', button.dataset.type === this.newType);
    }
    $('el-form').hidden = this.newType !== 'elevator';
    $('wp-list').replaceChildren(...this.groupedRows(waypoints));
    $('wp-empty').hidden = waypoints.length > 0;
    $('wp-filter').parentElement.hidden = waypoints.length === 0;
    const selected = this.selected();
    $('wp-editor').hidden = !selected;
    if (!selected) {
      return;
    }
    const pose = waypointPose(selected);
    const fields = {
      'wp-id': selected.id, 'wp-name': selected.name, 'wp-type': selected.type,
      'wp-x': pose.x.toFixed(POSITION_DECIMALS), 'wp-y': pose.y.toFixed(POSITION_DECIMALS),
      'wp-yaw': ((pose.yaw * 180) / Math.PI).toFixed(YAW_DECIMALS),
    };
    const info = elevatorInfo(selected);
    Object.assign(fields, {
      'wp-elev': info ? elevatorNumber(info.elevator) : '', 'wp-role': info ? info.role : '',
      'wp-order': info && info.order ? String(info.order) : '',
      'wp-door': info ? info.door : 'a',
      'wp-group': groupOf(selected),
    });
    for (const [id, value] of Object.entries(fields)) {
      if (document.activeElement !== $(id)) {
        $(id).value = value;
      }
    }
    if (info) {
      $('wp-elev-details').open = true;
    }
    if (info && elevatorNumber(info.elevator) !== '') {
      this.lastElevatorNumber = Number(elevatorNumber(info.elevator));
    }
    $('wp-order').disabled = $('wp-role').value !== 'route';
    $('wp-door').disabled = ['', 'cabin'].includes($('wp-role').value);
    $('wp-elev').disabled = !$('wp-role').value;
  }

  /** Noktanin suzgece uyup uymadigi (ad, kimlik, grup metni ve tur). */
  matchesFilter(waypoint) {
    const text = $('wp-filter').value.trim().toLowerCase();
    const type = $('wp-filter-type').value;
    if (type === 'elevator' ? !elevatorInfo(waypoint) : (type !== '' && waypoint.type !== type)) {
      return false;
    }
    if (text === '') {
      return true;
    }
    const haystack = `${waypoint.name} ${waypoint.id} ${groupOf(waypoint)}`.toLowerCase();
    return haystack.includes(text);
  }

  /**
   * Liste satirlari, agac olarak: grupsuz noktalar kok satirdir; her grup bir ust satirdir ve
   * noktalari alt satirlardir (ust satira tiklayinca katlanir). Suzgec varsa uyan noktalar
   * gosterilir ve gruplar acik tutulur.
   */
  groupedRows(waypoints) {
    const filtering = $('wp-filter').value.trim() !== '' || $('wp-filter-type').value !== '';
    const groups = new Map();
    for (const waypoint of waypoints.filter((item) => this.matchesFilter(item))) {
      const name = groupOf(waypoint);
      if (!groups.has(name)) {
        groups.set(name, []);
      }
      groups.get(name).push(waypoint);
    }
    const rows = (groups.get('') ?? []).map((waypoint) => this.row(waypoint, false));
    for (const [name, items] of groups) {
      if (name === '') {
        continue;
      }
      const folded = !filtering && this.collapsed.has(name);
      rows.push(h('li', {
        className: 'layer-row wp-group-head', title: 'Grubu aç / kapat',
        onClick: () => {
          if (folded) {
            this.collapsed.delete(name);
          } else {
            this.collapsed.add(name);
          }
          this.render();
        },
      }, h('span', { text: folded ? '▸' : '▾' }), h('span', { className: 'layer-name', text: name }),
      h('span', { className: 'count', text: String(items.length) })));
      if (!folded) {
        rows.push(...items.map((waypoint) => this.row(waypoint, true)));
      }
    }
    return rows;
  }

  /** Liste satiri: tur rengi, ad (yoksa kimlik) ve gorev etiketi; koordinat gosterilmez. */
  row(waypoint, child) {
    const pose = waypointPose(waypoint);
    const dot = h('span', { className: 'dot' });
    dot.style.background = WAYPOINT_TYPES[waypoint.type].color;
    const info = elevatorInfo(waypoint);
    const tag = info ? `${ELEVATOR_ROLES[info.role] || ''}${info.door === 'b' ? ' (B)' : ''}`.trim()
      : WAYPOINT_TYPES[waypoint.type].label;
    return h('li', {
      className: `layer-row ${child ? 'wp-child' : 'wp-root'}${waypoint.id === this.selectedId ? ' active' : ''}`,
      title: `${waypoint.id} · ${WAYPOINT_TYPES[waypoint.type].label} · x ${pose.x.toFixed(2)}, y ${pose.y.toFixed(2)}`,
      onClick: () => {
        this.select(waypoint.id);
        this.editor.centerOnWorld(pose.x, pose.y);
      },
    }, dot, h('span', { className: 'layer-name', text: waypoint.name || waypoint.id }),
    h('span', { className: 'wp-tag', text: tag }));
  }

  /** Asansor noktalarini rota sirasiyla ince kesikli cizgiyle birlestirir. */
  drawElevatorRoutes(ctx) {
    ctx.save();
    ctx.setLineDash([6, 5]);
    ctx.lineWidth = 2;
    ctx.strokeStyle = ELEVATOR_ROUTE_COLOR;
    for (const chain of Object.values(elevatorChains(this.document))) {
      if (chain.length < 2) {
        continue;
      }
      ctx.beginPath();
      chain.forEach((waypoint, index) => {
        const point = this.project(waypoint);
        if (index === 0) {
          ctx.moveTo(point.x, point.y);
        } else {
          ctx.lineTo(point.x, point.y);
        }
      });
      ctx.stroke();
    }
    ctx.restore();
  }

  /** Noktanin ekran konumu. */
  project(waypoint) {
    const { view } = this.editor;
    const { x, y } = waypointPose(waypoint);
    const cell = view.worldToCell(x, y);
    return view.cellToScreen(cell.x, cell.y);
  }

  /** Yon okunun ucunun ekran konumu (gorunum donukken de dogru yonde). */
  tip(pose) {
    const { view } = this.editor;
    const start = view.worldToCell(pose.x, pose.y);
    const ahead = view.worldToCell(pose.x + Math.cos(pose.yaw), pose.y + Math.sin(pose.yaw));
    const a = view.cellToScreen(start.x, start.y);
    const b = view.cellToScreen(ahead.x, ahead.y);
    const length = Math.hypot(b.x - a.x, b.y - a.y) || 1;
    return { x: a.x + ((b.x - a.x) / length) * ARROW_LENGTH_PX, y: a.y + ((b.y - a.y) / length) * ARROW_LENGTH_PX };
  }

  /** Tum noktalari cizer; override: surukleme onizlemesi {id, pose} (id null: yeni nokta). */
  draw(ctx, view, override = null) {
    const { waypoints } = this.document;
    if (waypoints.length === 0 && !override) {
      return false;
    }
    ctx.font = '12px system-ui, sans-serif';
    this.drawElevatorRoutes(ctx);
    for (const waypoint of waypoints) {
      const preview = override && override.id === waypoint.id ? override.pose : null;
      this.drawMarker(ctx, waypoint.type, preview ?? waypointPose(waypoint),
        waypoint.name || waypoint.id, waypoint.id === this.selectedId);
    }
    if (override && override.id === null) {
      this.drawMarker(ctx, this.newType === 'elevator' ? 'via' : this.newType, override.pose, '', true);
    }
    return true;
  }

  /** Tek nokta: daire, yon oku ve ad etiketi; secili noktada ok ucu tutamagi da cizilir. */
  drawMarker(ctx, type, pose, label, selected) {
    const { view } = this.editor;
    const cell = view.worldToCell(pose.x, pose.y);
    const p = view.cellToScreen(cell.x, cell.y);
    const tip = this.tip(pose);
    const color = WAYPOINT_TYPES[type].color;
    ctx.lineWidth = selected ? 3 : 2;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(p.x, p.y);
    ctx.lineTo(tip.x, tip.y);
    ctx.stroke();
    const angle = Math.atan2(tip.y - p.y, tip.x - p.x);
    ctx.beginPath();
    ctx.moveTo(tip.x + Math.cos(angle) * 7, tip.y + Math.sin(angle) * 7);
    ctx.lineTo(tip.x + Math.cos(angle + 2.5) * 6, tip.y + Math.sin(angle + 2.5) * 6);
    ctx.lineTo(tip.x + Math.cos(angle - 2.5) * 6, tip.y + Math.sin(angle - 2.5) * 6);
    ctx.closePath();
    ctx.fill();
    ctx.beginPath();
    ctx.arc(p.x, p.y, MARKER_RADIUS_PX, 0, 2 * Math.PI);
    ctx.fillStyle = type === 'goal' ? color : 'rgba(15, 23, 42, 0.85)';
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = selected ? '#ffffff' : color;
    ctx.stroke();
    if (label) {
      ctx.lineWidth = 3;
      ctx.strokeStyle = 'rgba(15, 23, 42, 0.9)';
      ctx.strokeText(label, p.x + 12, p.y - 10);
      ctx.fillStyle = '#ffffff';
      ctx.fillText(label, p.x + 12, p.y - 10);
    }
  }
}
