package com.example.agv_tablet_ui;

import java.io.File;
import java.util.Arrays;
import java.util.Comparator;
import java.util.Set;

/**
 * Sinirli boyutlu dosya onbellegi. Dosya adi icerigin sha256 ozetidir; en uzun suredir
 * kullanilmayan once silinir. Android bu klasoru kendisi de bosaltabilir, her okuma denetlenir.
 */
public class MediaCache {
    private static final String PART = ".part";

    private final File dir;

    public MediaCache(File dir) {
        this.dir = dir;
    }

    /** Dosya tam olarak onbellekteyse doner (son kullanim zamanini tazeler), yoksa null. */
    public synchronized File get(String sha256, long size) {
        File f = new File(dir, sha256);
        if (!f.isFile() || f.length() != size) return null;
        f.setLastModified(System.currentTimeMillis());
        return f;
    }

    /** Indirme sirasinda yazilacak gecici dosya. */
    public synchronized File partFile(String sha256) {
        dir.mkdirs();
        return new File(dir, sha256 + PART);
    }

    /** Dogrulanmis gecici dosyayi yerine tasir; basarisizsa null. */
    public synchronized File commit(File part, String sha256) {
        File target = new File(dir, sha256);
        if (target.exists()) target.delete();
        return part.renameTo(target) ? target : null;
    }

    /** Onceki oturumdan kalan yarim dosyalari siler. */
    public synchronized void removePartials() {
        for (File f : files()) {
            if (f.getName().endsWith(PART)) f.delete();
        }
    }

    /**
     * "need" baytlik yer acar: sinir asiliyorsa korunmayan dosyalari eskiden yeniye siler.
     * Yer acilamiyorsa false doner.
     */
    public synchronized boolean makeRoom(long need, long limit, Set<String> keep) {
        File[] all = files();
        long used = 0;
        for (File f : all) used += f.length();
        if (used + need <= limit) return true;
        // Korunanlarla birlikte zaten sigmiyorsa bosuna dosya silinmez.
        long kept = 0;
        for (File f : all) {
            if (keep.contains(f.getName())) kept += f.length();
        }
        if (need > 0 && kept + need > limit) return false;
        final long[] times = new long[all.length];
        Integer[] order = new Integer[all.length];
        for (int i = 0; i < all.length; i++) {
            times[i] = all[i].lastModified();
            order[i] = i;
        }
        Arrays.sort(order, new Comparator<Integer>() {
            @Override
            public int compare(Integer a, Integer b) {
                return Long.compare(times[a], times[b]);
            }
        });
        for (int i : order) {
            if (used + need <= limit) break;
            File f = all[i];
            if (keep.contains(f.getName()) || f.getName().endsWith(PART)) continue;
            long length = f.length();
            if (f.delete()) used -= length;
        }
        return used + need <= limit;
    }

    public synchronized long usedBytes() {
        long used = 0;
        for (File f : files()) used += f.length();
        return used;
    }

    /** Onbellegi tamamen bosaltir. */
    public synchronized void clear() {
        for (File f : files()) f.delete();
    }

    private File[] files() {
        File[] all = dir.listFiles();
        return all == null ? new File[0] : all;
    }
}
