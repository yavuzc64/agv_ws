'use strict';

/**
 * PNG, JPEG ve MP4 basliklarindan boyut okur; yalniz uyari uretmek icin kullanilir.
 * Taninmayan ya da bozuk icerikte null doner, hata firlatmaz.
 */

const PNG_MAGIC = '89504e470d0a1a0a';
const MP4_CONTAINERS = new Set(['moov', 'trak']);

/**
 * PNG genislik/yuksekligi.
 * @param {Buffer} buf Dosya icerigi.
 * @returns {{width:number,height:number}|null} Boyut.
 */
function pngSize(buf) {
  if (buf.length < 24 || buf.toString('hex', 0, 8) !== PNG_MAGIC) return null;
  return { width: buf.readUInt32BE(16), height: buf.readUInt32BE(20) };
}

/**
 * JPEG genislik/yuksekligi (ilk SOF bolumunden).
 * @param {Buffer} buf Dosya icerigi.
 * @returns {{width:number,height:number}|null} Boyut.
 */
function jpegSize(buf) {
  if (buf.length < 4 || buf.readUInt16BE(0) !== 0xffd8) return null;
  let at = 2;
  while (at + 9 < buf.length && buf[at] === 0xff) {
    const marker = buf[at + 1];
    const isFrame = marker >= 0xc0 && marker <= 0xcf && ![0xc4, 0xc8, 0xcc].includes(marker);
    if (isFrame) return { width: buf.readUInt16BE(at + 7), height: buf.readUInt16BE(at + 5) };
    at += 2 + buf.readUInt16BE(at + 2);
  }
  return null;
}

/**
 * MP4 kutularini gezip video boyutunu ve "faststart" (moov, mdat'tan once) bilgisini cikarir.
 * @param {Buffer} buf Dosya icerigi.
 * @returns {{width:number,height:number,faststart:boolean}|null} Bilgi; moov yoksa null.
 */
function mp4Info(buf) {
  const info = { width: 0, height: 0, faststart: false };
  let sawMoov = false;
  let sawMdat = false;
  const walk = (start, end) => {
    let at = start;
    while (at + 8 <= end) {
      let size = buf.readUInt32BE(at);
      const type = buf.toString('latin1', at + 4, at + 8);
      let header = 8;
      if (size === 1 && at + 16 <= end) {
        size = Number(buf.readBigUInt64BE(at + 8));
        header = 16;
      } else if (size === 0) size = end - at;
      if (size < header || at + size > end) return;
      if (type === 'mdat') sawMdat = true;
      if (type === 'moov') {
        sawMoov = true;
        info.faststart = !sawMdat;
      }
      // tkhd'nin son 8 bayti 16.16 sabit noktali genislik ve yuksekliktir; ses izinde sifirdir.
      if (type === 'tkhd' && size >= header + 8) {
        const width = buf.readUInt32BE(at + size - 8) >>> 16;
        const height = buf.readUInt32BE(at + size - 4) >>> 16;
        if (width * height > info.width * info.height) Object.assign(info, { width, height });
      }
      if (MP4_CONTAINERS.has(type)) walk(at + header, at + size);
      at += size;
    }
  };
  walk(0, buf.length);
  return sawMoov ? info : null;
}

module.exports = { pngSize, jpegSize, mp4Info };
