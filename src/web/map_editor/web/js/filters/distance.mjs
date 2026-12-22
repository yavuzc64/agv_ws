// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Kesin Oklid uzaklik donusumu (Felzenszwalb ve Huttenlocher, O(n)).
 * Global morfoloji degildir: yalniz analiz icin uzaklik olcer, haritayi degistirmez.
 */

const FAR = 1e12;

/** Tek satir / sutun icin 1B kare uzaklik donusumu; f giris, d cikis (uzunluk n). */
function transform1d(f, d, v, z, n) {
  let k = 0;
  v[0] = 0;
  z[0] = -Infinity;
  z[1] = Infinity;
  for (let q = 1; q < n; q++) {
    let s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
    while (s <= z[k]) {
      k -= 1;
      s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
    }
    k += 1;
    v[k] = q;
    z[k] = s;
    z[k + 1] = Infinity;
  }
  k = 0;
  for (let q = 0; q < n; q++) {
    while (z[k + 1] < q) {
      k += 1;
    }
    const delta = q - v[k];
    d[q] = delta * delta + f[v[k]];
  }
}

/**
 * Kaynak hucrelere (source[i] != 0) en yakin uzakligi [hucre] Float32Array olarak verir.
 * Kaynak hic yoksa her hucre icin buyuk bir deger (1e6) doner.
 */
export function distanceToSource(source, width, height) {
  const size = Math.max(width, height);
  const grid = new Float64Array(width * height);
  for (let i = 0; i < grid.length; i++) {
    grid[i] = source[i] ? 0 : FAR;
  }
  const f = new Float64Array(size);
  const d = new Float64Array(size);
  const v = new Int32Array(size);
  const z = new Float64Array(size + 1);
  for (let x = 0; x < width; x++) {
    for (let y = 0; y < height; y++) {
      f[y] = grid[y * width + x];
    }
    transform1d(f, d, v, z, height);
    for (let y = 0; y < height; y++) {
      grid[y * width + x] = d[y];
    }
  }
  for (let y = 0; y < height; y++) {
    const row = y * width;
    for (let x = 0; x < width; x++) {
      f[x] = grid[row + x];
    }
    transform1d(f, d, v, z, width);
    for (let x = 0; x < width; x++) {
      grid[row + x] = d[x];
    }
  }
  const result = new Float32Array(width * height);
  for (let i = 0; i < result.length; i++) {
    result[i] = grid[i] >= FAR ? 1e6 : Math.sqrt(grid[i]);
  }
  return result;
}
