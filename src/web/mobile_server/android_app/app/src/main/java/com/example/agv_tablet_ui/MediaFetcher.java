package com.example.agv_tablet_ui;

import java.io.Closeable;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.SocketTimeoutException;
import java.net.URL;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.Executor;

/**
 * Medya dosyalarini tek thread'de, oncelik sirasiyla ve hiz sinirli indirir. Gorev komutlarindan
 * ayri calisir; komut surerken bekler, ag kapaliysa kuyrugu tutar.
 */
public class MediaFetcher {

    /** Indirme sonucu; file basarisizsa null. */
    public interface Listener {
        void onDone(MediaAsset asset, File file);
    }

    /** Sunucu taban adresi (ayardan her istekte yeniden okunur). */
    public interface BaseUrl {
        String get();
    }

    /** Hemen oynatilacak dosya. */
    private static final int PRIORITY_DEMAND = 0;
    private static final int CONNECT_TIMEOUT_MS = 3000;
    private static final int READ_TIMEOUT_MS = 8000;
    private static final long SLOW_WINDOW_NS = 3000000000L;
    private static final int POLL_MS = 100;

    private static final int DONE = 0;
    private static final int FAILED = 1;
    private static final int ABORTED = 2;

    private static final class Task {
        final MediaAsset asset;
        int priority;
        final List<Listener> listeners = new ArrayList<>();

        Task(MediaAsset asset, int priority) {
            this.asset = asset;
            this.priority = priority;
        }
    }

    private final MediaCache cache;
    private final MediaGate gate;
    private final BaseUrl base;
    private final Executor callbacks;

    // Asagidaki alanlar "this" kilidi altinda okunur/yazilir.
    private final Map<String, Task> tasks = new LinkedHashMap<>();
    private Set<String> planned = new HashSet<>();
    private Listener observer;
    private Thread thread;
    private boolean running = true;

    public MediaFetcher(MediaCache cache, MediaGate gate, BaseUrl base, Executor callbacks) {
        this.cache = cache;
        this.gate = gate;
        this.base = base;
        this.callbacks = callbacks;
    }

    /** Her basarili indirmede cagrilir. */
    public synchronized void setObserver(Listener value) {
        observer = value;
    }

    /**
     * Onceden indirilecekler listesini degistirir. Listede olmayan ve bekleyeni olmayan isler
     * iptal edilir. priorities: assets ile ayni sirada, 1 ve uzeri (kucuk olan once).
     */
    public synchronized void setPlan(List<MediaAsset> assets, List<Integer> priorities) {
        Set<String> next = new HashSet<>();
        for (MediaAsset a : assets) next.add(a.sha256);
        planned = next;
        List<String> drop = new ArrayList<>();
        for (Map.Entry<String, Task> e : tasks.entrySet()) {
            if (e.getValue().listeners.isEmpty() && !next.contains(e.getKey())) drop.add(e.getKey());
        }
        for (String sha : drop) tasks.remove(sha);
        for (int i = 0; i < assets.size(); i++) {
            MediaAsset a = assets.get(i);
            if (cache.get(a.sha256, a.size) != null) continue;
            Task t = tasks.get(a.sha256);
            if (t == null) tasks.put(a.sha256, new Task(a, priorities.get(i)));
            else if (t.listeners.isEmpty()) t.priority = priorities.get(i);
        }
        wake();
    }

    /** Dosyayi en one alir; hazir olunca (ya da basarisiz olunca) listener cagrilir. */
    public synchronized void demand(MediaAsset asset, Listener listener) {
        File ready = cache.get(asset.sha256, asset.size);
        if (ready != null) {
            deliver(listener, asset, ready);
            return;
        }
        Task t = tasks.get(asset.sha256);
        if (t == null) {
            t = new Task(asset, PRIORITY_DEMAND);
            tasks.put(asset.sha256, t);
        }
        t.priority = PRIORITY_DEMAND;
        t.listeners.add(listener);
        wake();
    }

    /** Tum isleri iptal eder; bekleyenlere cevap donmez. */
    public synchronized void clear() {
        tasks.clear();
        planned = new HashSet<>();
    }

    /** Thread'i sonlandirir; nesne bir daha kullanilmaz. */
    public synchronized void shutdown() {
        running = false;
        tasks.clear();
        notifyAll();
    }

    private void wake() {
        if (!running || tasks.isEmpty()) return;
        if (thread == null) {
            thread = new Thread(new Runnable() {
                @Override
                public void run() {
                    loop();
                }
            }, "agv-media");
            thread.setDaemon(true);
            thread.setPriority(Thread.MIN_PRIORITY);
            thread.start();
        }
        notifyAll();
    }

    private void loop() {
        cache.removePartials();
        while (true) {
            Task task;
            synchronized (this) {
                if (!running) return;
                task = gate.networkAllowed() && !gate.downloadsPaused() ? best() : null;
                if (task == null) {
                    try {
                        // Bos kuyrukta uyu; is var ama ag kapaliysa arada bir yokla.
                        wait(tasks.isEmpty() ? 0 : POLL_MS * 3);
                    } catch (InterruptedException e) {
                        return;
                    }
                    continue;
                }
            }
            File[] out = new File[1];
            int result;
            try {
                result = download(task, out);
            } catch (RuntimeException e) {
                result = FAILED;
            }
            if (result != ABORTED) finish(task, out[0]);
        }
    }

    private synchronized Task best() {
        Task best = null;
        for (Task t : tasks.values()) {
            if (best == null || t.priority < best.priority) best = t;
        }
        return best;
    }

    private synchronized void finish(Task task, File file) {
        if (tasks.get(task.asset.sha256) != task) return;
        tasks.remove(task.asset.sha256);
        if (file != null && observer != null) deliver(observer, task.asset, file);
        for (Listener l : task.listeners) deliver(l, task.asset, file);
    }

    private void deliver(final Listener listener, final MediaAsset asset, final File file) {
        callbacks.execute(new Runnable() {
            @Override
            public void run() {
                listener.onDone(asset, file);
            }
        });
    }

    /** Is iptal edildi, ag kapandi ya da daha acil bir dosya bekliyor. */
    private synchronized boolean shouldAbort(Task task) {
        if (!running || tasks.get(task.asset.sha256) != task || !gate.networkAllowed()) return true;
        Task first = best();
        return first != null && first != task && task.priority > PRIORITY_DEMAND
                && first.priority == PRIORITY_DEMAND;
    }

    private synchronized Set<String> protectedFiles() {
        Set<String> keep = new HashSet<>(planned);
        keep.addAll(tasks.keySet());
        return keep;
    }

    private int download(Task task, File[] out) {
        MediaAsset asset = task.asset;
        File ready = cache.get(asset.sha256, asset.size);
        if (ready != null) {
            out[0] = ready;
            return DONE;
        }
        if (!cache.makeRoom(asset.size, gate.cacheLimit(), protectedFiles())) return FAILED;
        HttpURLConnection conn = null;
        File part = null;
        try {
            conn = (HttpURLConnection) new URL(base.get() + asset.url).openConnection();
            conn.setConnectTimeout(CONNECT_TIMEOUT_MS);
            conn.setReadTimeout(READ_TIMEOUT_MS);
            if (conn.getResponseCode() != 200) return FAILED;
            part = cache.partFile(asset.sha256);
            MessageDigest digest = MessageDigest.getInstance("SHA-256");
            InputStream in = conn.getInputStream();
            int result = FAILED;
            try {
                OutputStream file = new FileOutputStream(part);
                try {
                    result = copy(task, in, file, digest);
                } finally {
                    close(file);
                }
            } finally {
                // Kalan veri bosuna okunmasin diye yarida kalan baglanti akistan once kesilir.
                if (result != DONE) conn.disconnect();
                close(in);
            }
            if (result != DONE) return result;
            if (part.length() != asset.size || !asset.sha256.equals(hex(digest.digest()))) return FAILED;
            out[0] = cache.commit(part, asset.sha256);
            return out[0] != null ? DONE : FAILED;
        } catch (SocketTimeoutException e) {
            gate.suspend("indirme zaman aşımı");
            return ABORTED;
        } catch (IOException | NoSuchAlgorithmException e) {
            return FAILED;
        } finally {
            if (part != null && part.exists()) part.delete();
            if (conn != null) conn.disconnect();
        }
    }

    private int copy(Task task, InputStream in, OutputStream out, MessageDigest digest) throws IOException {
        byte[] chunk = new byte[8192];
        long total = 0;
        long readNs = 0;
        long activeNs = 0;
        while (true) {
            while (gate.downloadsPaused() && !shouldAbort(task)) sleep(POLL_MS);
            if (shouldAbort(task)) return ABORTED;
            long start = System.nanoTime();
            int n = in.read(chunk);
            readNs += System.nanoTime() - start;
            if (n < 0) return DONE;
            total += n;
            if (total > task.asset.size) return FAILED;
            out.write(chunk, 0, n);
            digest.update(chunk, 0, n);
            // Hiz siniri: gecen sure, bu kadar veri icin gereken sureden kisaysa bekle.
            int max = gate.maxKbPerS();
            long spentNs = System.nanoTime() - start;
            if (max > 0) {
                long ahead = total * 1000L / (max * 1024L) - (activeNs + spentNs) / 1000000L;
                if (ahead > 0) sleep(Math.min(ahead, 500));
            }
            activeNs += System.nanoTime() - start;
            // Yalniz okumada gecen sure olculur; sinirlama beklemesi yavaslik sayilmaz.
            if (readNs > SLOW_WINDOW_NS && total * 1e9 / readNs < gate.minKbPerS() * 1024.0) {
                gate.suspend("yavaş indirme");
                return ABORTED;
            }
        }
    }

    /** Kapatma hatasi sonucu degistirmez; dosya boyut ve ozetle ayrica dogrulanir. */
    private static void close(Closeable c) {
        try {
            c.close();
        } catch (IOException ignored) {
        }
    }

    private static void sleep(long ms) throws IOException {
        try {
            Thread.sleep(ms);
        } catch (InterruptedException e) {
            throw new IOException("durduruldu");
        }
    }

    private static String hex(byte[] bytes) {
        StringBuilder sb = new StringBuilder(bytes.length * 2);
        for (byte b : bytes) sb.append(Character.forDigit((b >> 4) & 15, 16)).append(Character.forDigit(b & 15, 16));
        return sb.toString();
    }
}
