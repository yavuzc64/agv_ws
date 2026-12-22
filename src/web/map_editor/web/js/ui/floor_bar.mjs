// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

// Kat tablosu: sahnenin kenarinda her kat icin bir oval dugme; tiklayinca o katin haritasi acilir.

/** Kat sirasi: sayisal katlar sayiya gore, digerleri ada gore. */
function compareFloors(a, b) {
  return Number(a) - Number(b) || a.localeCompare(b);
}

/**
 * Haritalari kata gore gruplar: [{floor, maps, published}]; katsiz haritalar disarida kalir.
 * published: o katin yayinlanmis paketinin editor haritasi (listede basa alinir).
 */
export function groupByFloor(maps, publishedByFloor) {
  const floors = {};
  for (const map of maps) {
    if (map.floor) {
      (floors[map.floor] ??= []).push(map.id);
    }
  }
  return Object.keys(floors).sort(compareFloors).map((floor) => {
    const published = publishedByFloor[floor]?.editor_map ?? null;
    const ids = floors[floor].sort((a, b) => Number(b === published) - Number(a === published));
    return { floor, maps: ids, published: ids.includes(published) };
  });
}

/** Dugmeleri cizer; ayni katta birden fazla harita varsa tekrar tiklama sirayla gezer. */
export function renderFloorBar(element, groups, currentMapId, onSelect) {
  element.hidden = groups.length === 0;
  element.replaceChildren(...groups.map((group) => {
    const button = document.createElement('button');
    button.type = 'button';
    button.textContent = `Kat ${group.floor}`;
    const index = group.maps.indexOf(currentMapId);
    button.className = ['floor-chip', group.published ? 'published' : '',
      index >= 0 ? 'active' : ''].filter(Boolean).join(' ');
    button.title = `${group.maps.join(', ')}${group.published ? ' (yayinlanmis)' : ''}`;
    button.addEventListener('click', () => onSelect(group.maps[(index + 1) % group.maps.length]));
    return button;
  }));
}
