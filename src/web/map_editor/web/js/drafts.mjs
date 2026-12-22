// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/**
 * Kaydedilmemis duzenlemelerin tarayici icindeki taslak deposu (IndexedDB).
 * Sunucuya hicbir sey gondermez; sekme kapanir veya tarayici coker ise isin kaybolmamasi
 * icindir. Harita basina tek taslak tutulur. Depo kullanilamazsa (gizli pencere vb.)
 * tum islemler sessizce bos doner; editor taslaksiz calismaya devam eder.
 */

const DATABASE_NAME = 'map_editor';
const DATABASE_VERSION = 1;
const STORE_NAME = 'drafts';

let databasePromise = null;

/** Veritabanini bir kez acar; acilamazsa null cozer. */
function openDatabase() {
  if (databasePromise) {
    return databasePromise;
  }
  databasePromise = new Promise((resolve) => {
    try {
      const request = indexedDB.open(DATABASE_NAME, DATABASE_VERSION);
      request.onupgradeneeded = () => request.result.createObjectStore(STORE_NAME);
      request.onsuccess = () => resolve(request.result);
      request.onerror = () => resolve(null);
    } catch {
      resolve(null);
    }
  });
  return databasePromise;
}

/** Tek bir depo istegini Promise olarak calistirir; hata olursa null cozer. */
async function run(mode, action) {
  const database = await openDatabase();
  if (!database) {
    return null;
  }
  return new Promise((resolve) => {
    try {
      const transaction = database.transaction(STORE_NAME, mode);
      const request = action(transaction.objectStore(STORE_NAME));
      request.onsuccess = () => resolve(request.result ?? null);
      request.onerror = () => resolve(null);
    } catch {
      resolve(null);
    }
  });
}

/** Haritanin taslagini yazar (oncekinin ustune). */
export function saveDraft(draft) {
  return run('readwrite', (store) => store.put(draft, draft.mapId));
}

/** Haritanin taslagini okur; yoksa null. */
export function loadDraft(mapId) {
  return run('readonly', (store) => store.get(mapId));
}

/** Haritanin taslagini siler. */
export function deleteDraft(mapId) {
  return run('readwrite', (store) => store.delete(mapId));
}
