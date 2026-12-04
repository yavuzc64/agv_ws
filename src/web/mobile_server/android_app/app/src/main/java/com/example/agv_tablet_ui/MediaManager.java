package com.example.agv_tablet_ui;

import android.content.Context;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;
import android.widget.FrameLayout;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Medya katmaninin ekrana bakan tek yuzu: SSE olaylarini (media_config, prefetch, scene, cue)
 * indirme ve oynatma parcalarina dagitir. Buradaki hicbir hata gorev kontrollerini etkilemez.
 */
public class MediaManager {

    private static final String TAG = "agv-media";

    private final Settings settings;
    private final Runnable onStateChanged;
    private final Handler main = new Handler(Looper.getMainLooper());
    private final MediaGate gate = MediaGate.get();
    private final MediaCache cache;
    private final MediaFetcher fetcher;
    private final MediaOverlay overlay;
    private final CuePlayer player;

    private final List<MediaAsset> pinned = new ArrayList<>();
    private final List<MediaAsset> prefetch = new ArrayList<>();
    private final List<Integer> prefetchRank = new ArrayList<>();
    private final Map<String, CuePlayer.Cue> local = new HashMap<>();
    private final Map<String, Long> localPlayedAt = new HashMap<>();
    private CuePlayer.Cue scene;
    private boolean lostConnection = false;

    public MediaManager(Context context, Settings settings, FrameLayout overlayRoot,
                        MediaOverlay.Anchors anchors, Runnable onStateChanged) {
        this.settings = settings;
        this.onStateChanged = onStateChanged;
        cache = new MediaCache(cacheDir(context));
        MediaFetcher.BaseUrl base = settings::getBaseUrl;
        fetcher = new MediaFetcher(cache, gate, base, main::post);
        overlay = new MediaOverlay(context, overlayRoot, anchors);
        player = new CuePlayer(cache, fetcher, gate, overlay, base, () -> playLocal("visual_tap"));
        fetcher.setObserver(player::onCached);
        gate.setMuted(settings.isMediaMuted());
        gate.setOnSuspend(() -> main.post(player::onSuspended));
    }

    public static File cacheDir(Context context) {
        return new File(context.getCacheDir(), "media");
    }

    public static boolean isMediaEvent(String name) {
        return "media_config".equals(name) || "prefetch".equals(name)
                || "scene".equals(name) || "cue".equals(name);
    }

    public void onEvent(String name, JSONObject data) {
        try {
            if ("media_config".equals(name)) {
                applyConfig(data);
            } else if ("prefetch".equals(name)) {
                readPrefetch(data);
                updatePlan();
            } else if ("scene".equals(name)) {
                scene = CuePlayer.Cue.fromJson(data);
                if (gate.enabled()) player.setScene(scene);
            } else if ("cue".equals(name)) {
                CuePlayer.Cue cue = CuePlayer.Cue.fromJson(data);
                if (cue != null && gate.enabled()) player.playCue(cue);
            }
        } catch (RuntimeException e) {
            Log.w(TAG, "medya olayi islenemedi: " + name, e);
        }
    }

    public void onConnected() {
        gate.setConnected(true);
        if (!lostConnection) return;
        lostConnection = false;
        // Kopup gelen agda once kontroller toparlansin; onbellektekiler yine calinir.
        gate.suspend("bağlantı koptu");
        playLocal("reconnected");
    }

    public void onDisconnected() {
        gate.setConnected(false);
        lostConnection = true;
        scene = null;
        player.stopVisual();
        playLocal("disconnected");
    }

    /** Ekran arka plana gecti: her sey durur; yeni baglantida ayar bastan gelir. */
    public void stop() {
        player.stopAll();
        fetcher.clear();
        gate.resetServer();
        lostConnection = false;
        scene = null;
        prefetch.clear();
        prefetchRank.clear();
        onStateChanged.run();
    }

    public void shutdown() {
        stop();
        fetcher.shutdown();
        overlay.shutdown();
        gate.setOnSuspend(null);
    }

    public boolean serverEnabled() {
        return gate.serverEnabled();
    }

    public boolean muted() {
        return gate.muted();
    }

    /** Tabletten kapatma; sunucu kapattiysa buradan acilamaz. */
    public void setMuted(boolean muted) {
        settings.setMediaMuted(muted);
        gate.setMuted(muted);
        if (muted) {
            player.stopAll();
            fetcher.clear();
        } else if (gate.enabled()) {
            updatePlan();
            player.setScene(scene);
        }
        onStateChanged.run();
    }

    public void setHelpMode(boolean help) {
        overlay.setHelpMode(help);
    }

    public void relayout() {
        overlay.relayout();
    }

    /** REST komutlari surerken indirmeyi bekletir ve yavasligi bildirir. */
    public ApiClient.Monitor commandMonitor() {
        return new ApiClient.Monitor() {
            @Override
            public void onRequestStart() {
                gate.commandStarted();
            }

            @Override
            public void onRequestEnd(String path, long durationMs) {
                gate.commandFinished(path, durationMs);
            }
        };
    }

    private void applyConfig(JSONObject c) {
        boolean enabled = c.optBoolean("enabled", false);
        JSONObject suspend = c.optJSONObject("auto_suspend");
        if (suspend == null) suspend = new JSONObject();
        gate.applyConfig(enabled,
                c.optLong("cache_limit_bytes", 0),
                c.optInt("max_download_kb_s", 300),
                suspend.optBoolean("enabled", true),
                suspend.optInt("command_ms", 1500),
                suspend.optInt("min_kb_s", 20),
                suspend.optInt("suspend_s", 120));
        if (c.optBoolean("purge_cache", false)) {
            player.stopAll();
            fetcher.clear();
            cache.clear();
        }
        pinned.clear();
        local.clear();
        if (!enabled) {
            player.stopAll();
            fetcher.clear();
            prefetch.clear();
            prefetchRank.clear();
            scene = null;
        } else {
            JSONArray items = c.optJSONArray("pinned");
            for (int i = 0; items != null && i < items.length(); i++) {
                MediaAsset a = MediaAsset.fromJson(items.optJSONObject(i));
                if (a != null && !a.stream) pinned.add(a);
            }
            JSONObject triggers = c.optJSONObject("local");
            for (String name : new String[]{"disconnected", "reconnected", "visual_tap"}) {
                CuePlayer.Cue cue = CuePlayer.Cue.fromJson(triggers == null ? null : triggers.optJSONObject(name));
                if (cue != null) local.put(name, cue);
            }
            // Sinir kuculduyse fazlasi hemen silinir.
            cache.makeRoom(0, gate.cacheLimit(), plannedFiles());
            updatePlan();
        }
        onStateChanged.run();
    }

    private void readPrefetch(JSONObject data) {
        prefetch.clear();
        prefetchRank.clear();
        JSONArray items = data.optJSONArray("items");
        for (int i = 0; items != null && i < items.length(); i++) {
            JSONObject o = items.optJSONObject(i);
            MediaAsset a = MediaAsset.fromJson(o);
            if (a == null || a.stream) continue;
            prefetch.add(a);
            // Sira: 0 hemen gereken, 1 simdiki durum, 2 sabit dosyalar, 3 komsu durumlar.
            prefetchRank.add(o.optInt("priority", 1) == 0 ? 1 : 3);
        }
    }

    private Set<String> plannedFiles() {
        Set<String> keep = new HashSet<>();
        for (MediaAsset a : pinned) keep.add(a.sha256);
        for (MediaAsset a : prefetch) keep.add(a.sha256);
        return keep;
    }

    private void updatePlan() {
        if (!gate.enabled()) {
            fetcher.clear();
            return;
        }
        List<MediaAsset> assets = new ArrayList<>(prefetch);
        List<Integer> ranks = new ArrayList<>(prefetchRank);
        for (MediaAsset a : pinned) {
            assets.add(a);
            ranks.add(2);
        }
        fetcher.setPlan(assets, ranks);
        List<MediaAsset> sounds = new ArrayList<>();
        for (MediaAsset a : assets) {
            if ("sound".equals(a.role)) sounds.add(a);
        }
        player.syncSounds(sounds);
    }

    private void playLocal(String name) {
        CuePlayer.Cue cue = local.get(name);
        if (cue == null || !gate.enabled()) return;
        long now = SystemClock.elapsedRealtime();
        Long last = localPlayedAt.get(name);
        if (last != null && now - last < cue.cooldownMs) return;
        localPlayedAt.put(name, now);
        player.playCue(cue);
    }
}
