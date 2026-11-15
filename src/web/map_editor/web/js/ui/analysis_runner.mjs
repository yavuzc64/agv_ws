// Copyright 2026 agv
// Licensed under the Apache License, Version 2.0.

/** Analiz worker'ini yonetir: istek-cevap eslemesi ve "en son istek kazanir" sirasi. */

/** Worker'a istek yollayan ve cevabi Promise olarak veren sarmalayici. */
export class AnalysisRunner {
  /** Worker henuz acilmaz; ilk istekte kurulur. */
  constructor() {
    this.worker = null;
    this.nextId = 1;
    this.pending = new Map();
    this.chains = new Map();
  }

  /** Worker'i (yoksa) kurar ve olaylarini baglar. */
  ensureWorker() {
    if (this.worker) {
      return;
    }
    this.worker = new Worker(new URL('../filters/worker.mjs', import.meta.url), { type: 'module' });
    this.worker.onmessage = (event) => {
      const entry = this.pending.get(event.data.id);
      if (!entry) {
        return;
      }
      this.pending.delete(event.data.id);
      if (event.data.ok) {
        entry.resolve(event.data.result);
      } else {
        entry.reject(new Error(event.data.error));
      }
    };
    this.worker.onerror = (event) => {
      for (const entry of this.pending.values()) {
        entry.reject(new Error(event.message || 'analiz worker hatasi'));
      }
      this.pending.clear();
      this.worker = null;
    };
  }

  /** Worker'a tek istek yollar; cevap gelince cozulur. */
  request(type, payload) {
    this.ensureWorker();
    const id = this.nextId++;
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject });
      this.worker.postMessage({ id, type, ...payload });
    });
  }

  /**
   * Ayni anahtarli istekleri sirayla, araya girenlerin yalniz en sonuncusunu calistirir.
   * Atlanan istegin Promise'i null ile cozulur; boylece hizli ardisik duzenlemelerde
   * eski sonuc ekrana gelmez ve worker kuyrukta birikmez.
   */
  latest(key, type, makePayload) {
    const state = this.chains.get(key) ?? { running: false, queued: null };
    this.chains.set(key, state);
    return new Promise((resolve, reject) => {
      const job = { type, makePayload, resolve, reject };
      if (state.running) {
        if (state.queued) {
          state.queued.resolve(null);
        }
        state.queued = job;
        return;
      }
      this.runJob(state, job);
    });
  }

  /** Isi calistirir; bitince kuyruktaki varsa onu baslatir. */
  runJob(state, job) {
    state.running = true;
    this.request(job.type, job.makePayload())
      .then(job.resolve, job.reject)
      .finally(() => {
        state.running = false;
        const next = state.queued;
        state.queued = null;
        if (next) {
          this.runJob(state, next);
        }
      });
  }
}
