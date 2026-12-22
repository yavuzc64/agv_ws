// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Sunucu JSON API istemcisi ve base64 donusumleri. */

/** JSON istegi gonderir; sunucu hata dondururse mesajiyla Error atar. */
async function request(method, path, body) {
  const options = { method, headers: {} };
  if (body !== undefined) {
    options.headers['Content-Type'] = 'application/json';
    options.body = JSON.stringify(body);
  }
  let response;
  try {
    response = await fetch(path, options);
  } catch (error) {
    throw new Error('Sunucuya ulaşılamadı. Editör düğümü çalışıyor mu?');
  }
  const data = await response.json().catch(() => ({}));
  if (!response.ok) {
    throw new Error(data.error || `HTTP ${response.status}`);
  }
  return data;
}

/** Haritalari ve ice aktarilabilir dosyalari listeler. */
export const listMaps = () => request('GET', '/api/maps');

/** Haritanin revizyonlarini getirir. */
export const getMap = (mapId) => request('GET', `/api/maps/${encodeURIComponent(mapId)}`);

/** Revizyonun pikselleriyle birlikte haritasini getirir. */
export const getRevision = (mapId, revision) =>
  request('GET', `/api/maps/${encodeURIComponent(mapId)}/revisions/${encodeURIComponent(revision)}`);

/** Yeni revizyon kaydeder. */
export const saveRevision = (mapId, payload) =>
  request('POST', `/api/maps/${encodeURIComponent(mapId)}/revisions`, payload);

/** Revizyonu etkinlestirir. */
export const activateRevision = (mapId, revision) =>
  request('POST', `/api/maps/${encodeURIComponent(mapId)}/active`, { revision });

/** Kokteki eski bicimli haritayi kopyalayarak ice aktarir. */
export const importMap = (source, mapId) =>
  request('POST', '/api/maps/import', { source, map_id: mapId });

/** Bos harita olusturur. */
export const createBlankMap = (payload) => request('POST', '/api/maps/new', payload);

/** base64 metnini bayt dizisine cevirir. */
export function base64ToBytes(text) {
  const binary = atob(text);
  const bytes = new Uint8Array(binary.length);
  for (let k = 0; k < binary.length; k++) {
    bytes[k] = binary.charCodeAt(k);
  }
  return bytes;
}

/** Bayt dizisini base64 metnine cevirir; buyuk dizilerde yigin tasmasin diye parcalar. */
export function bytesToBase64(bytes) {
  const chunkSize = 0x8000;
  let binary = '';
  for (let k = 0; k < bytes.length; k += chunkSize) {
    binary += String.fromCharCode.apply(null, bytes.subarray(k, k + chunkSize));
  }
  return btoa(binary);
}

/** Robot profili: elle kayit varsa o, yoksa Nav2 param dosyasindan, yoksa bos. */
export const getProfile = () => request('GET', '/api/profile');

/** Yuklenen Nav2 param dosyasi metninden ham profil cikarir. */
export const parseProfile = (yamlText) => request('POST', '/api/profile/parse', { yaml_text: yamlText });

/** Ham profili maps_dir/robot_profile.yaml dosyasina yazar. */
export const saveProfile = (raw) => request('POST', '/api/profile', { raw });

/** Kat hizalamalarini listeler (stale: ham harita degismis). */
export const getAlignments = () => request('GET', '/api/alignments');

/** Hizalama kaydeder: transform [x, y, yaw] b -> a (metre, rad). */
export const saveAlignment = (payload) => request('POST', '/api/alignments', payload);

/** Haritanin bina katini kaydeder. */
export const setFloor = (mapId, floor) =>
  request('POST', `/api/maps/${encodeURIComponent(mapId)}/floor`, { floor });

/** Etkin revizyonu katinin navigasyon paketi olarak yayinlar. */
export const publishMap = (mapId) =>
  request('POST', `/api/maps/${encodeURIComponent(mapId)}/publish`, {});
