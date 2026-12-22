package com.example.agv_tablet_ui;

import android.media.AudioAttributes;
import android.media.MediaPlayer;
import android.media.SoundPool;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;

import org.json.JSONObject;

import java.io.File;
import java.io.IOException;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Sunucunun "scene" (durum surdukce) ve "cue" (tek seferlik) komutlarini oynatir: efekt SoundPool,
 * konusma tek MediaPlayer, dongulu muzik MusicPlayer, gorsel MediaOverlay. Tum metotlar ana
 * thread'den cagrilir.
 */
public class CuePlayer implements MediaOverlay.Listener {

    private static final long DEFAULT_POPUP_MS = 6000;
    private static final long MAX_VIDEO_POPUP_MS = 60000;

    /** Bir scene/cue komutunun cozulmus hali. */
    public static final class Cue {
        String key;
        int priority;
        long maxLateMs;
        long speechDelayMs;
        long cooldownMs;
        MediaAsset sound;
        MediaAsset speech;
        MediaAsset music;
        float musicVolume;
        MediaAsset visual;
        JSONObject display;

        /** Bos sahnede (key null) null doner. */
        static Cue fromJson(JSONObject o) {
            if (o == null || o.isNull("key")) return null;
            Cue c = new Cue();
            c.key = o.optString("key");
            c.priority = o.optInt("priority", 0);
            c.maxLateMs = o.optLong("max_late_ms", 2000);
            c.speechDelayMs = o.optLong("speech_delay_ms", 0);
            c.cooldownMs = Math.round(o.optDouble("cooldown_s", 0) * 1000);
            c.sound = MediaAsset.fromJson(o.optJSONObject("sound"));
            c.speech = MediaAsset.fromJson(o.optJSONObject("speech"));
            c.music = MediaAsset.fromJson(o.optJSONObject("music"));
            c.musicVolume = (float) Math.max(0, Math.min(1, o.optDouble("music_volume", 0.5)));
            c.visual = MediaAsset.fromJson(o.optJSONObject("visual"));
            JSONObject display = o.optJSONObject("display");
            c.display = display != null ? display : new JSONObject();
            return c;
        }

        boolean hasVisual() {
            return !"none".equals(display.optString("layout"))
                    && (visual != null || !display.optString("text", "").isEmpty());
        }

        boolean staysUntilTapped() {
            return "fullscreen".equals(display.optString("layout"))
                    && !"auto".equals(display.optString("dismiss"))
                    && display.optDouble("duration_s", 0) <= 0;
        }
    }

    private interface Ready {
        /** asset null: yalniz yazi. file null ve asset dolu: akis. */
        void ready(MediaAsset asset, File file);
    }

    private static final class Sample {
        int id;
        boolean loaded;
        long playUntil;
    }

    private final MediaCache cache;
    private final MediaFetcher fetcher;
    private final MediaGate gate;
    private final MediaOverlay overlay;
    private final MediaFetcher.BaseUrl base;
    private final Runnable onTap;
    private final Handler handler = new Handler(Looper.getMainLooper());

    private SoundPool pool;
    private final Map<String, Sample> samples = new HashMap<>();
    private Set<String> wantedSounds = new HashSet<>();
    private MediaPlayer speech;
    private int speechPriority;
    private final MusicPlayer music = new MusicPlayer();

    private Cue scene;
    private boolean sceneDismissed;
    private Cue popup;
    /** stopAll ile artar: eski ses istekleri yok sayilir. */
    private int session = 0;
    /** stopVisual ile artar: eski gorsel istekleri yok sayilir. */
    private int visualSession = 0;

    private final Runnable popupTimeout = this::endPopup;
    private final Runnable sceneTimeout = () -> {
        sceneDismissed = true;
        if (popup == null) hideOverlay();
    };

    public CuePlayer(MediaCache cache, MediaFetcher fetcher, MediaGate gate, MediaOverlay overlay,
                     MediaFetcher.BaseUrl base, Runnable onTap) {
        this.cache = cache;
        this.fetcher = fetcher;
        this.gate = gate;
        this.overlay = overlay;
        this.base = base;
        this.onTap = onTap;
        overlay.setListener(this);
    }

    // ---- Komutlar ----

    public void playCue(final Cue c) {
        long deadline = SystemClock.elapsedRealtime() + c.maxLateMs;
        playAudio(c, deadline);
        if (!c.hasVisual() || (popup != null && c.priority < popup.priority)) return;
        final int token = visualSession;
        resolve(c.visual, deadline, (asset, file) -> {
            if (token == visualSession) showPopup(c, asset, file);
        });
    }

    /** Gecerli sahneyi degistirir; ayni anahtar tekrar gelirse bir sey yapmaz. */
    public void setScene(Cue next) {
        if (next == null ? scene == null : scene != null && next.key.equals(scene.key)) return;
        scene = next;
        sceneDismissed = false;
        handler.removeCallbacks(sceneTimeout);
        if (popup == null) {
            overlay.hide();
            showScene();
        }
        syncMusic();
        if (next != null) playAudio(next, SystemClock.elapsedRealtime() + next.maxLateMs);
    }

    /** Sahneyi, gorselleri ve muzigi kaldirir (baglanti koptu: sunucu durumu artik bilinmiyor). */
    public void stopVisual() {
        visualSession++;
        scene = null;
        popup = null;
        sceneDismissed = false;
        handler.removeCallbacks(popupTimeout);
        handler.removeCallbacks(sceneTimeout);
        overlay.hide();
        music.stop();
    }

    /** Her seyi durdurur ve ses/video kaynaklarini birakir. */
    public void stopAll() {
        session++;
        stopVisual();
        handler.removeCallbacksAndMessages(null);
        releaseSpeech();
        if (pool != null) {
            pool.release();
            pool = null;
        }
        samples.clear();
        wantedSounds = new HashSet<>();
    }

    /** Ag askiya alindi: akisla oynayan video kesilir. */
    public void onSuspended() {
        if (!overlay.isStreaming()) return;
        if (popup != null) {
            endPopup();
        } else {
            sceneDismissed = true;
            overlay.hide();
        }
    }

    // ---- Dosya hazirlama ----

    /** deadline 0: ne zaman hazir olursa. Sure gectiyse ya da dosya alinamazsa hic cagrilmaz. */
    private void resolve(MediaAsset asset, final long deadline, final Ready ready) {
        if (asset == null) {
            ready.ready(null, null);
            return;
        }
        if (asset.stream) {
            if ("video".equals(asset.type) && gate.networkAllowed()) ready.ready(asset, null);
            return;
        }
        File file = cache.get(asset.sha256, asset.size);
        if (file != null) {
            ready.ready(asset, file);
            return;
        }
        if (!gate.networkAllowed()) return;
        final int token = session;
        fetcher.demand(asset, (a, f) -> {
            boolean inTime = deadline == 0 || SystemClock.elapsedRealtime() <= deadline;
            if (f != null && token == session && inTime) ready.ready(a, f);
        });
    }

    // ---- Gorsel ----

    private void showScene() {
        final Cue c = scene;
        if (c == null || sceneDismissed || popup != null || !c.hasVisual()) return;
        final int token = visualSession;
        resolve(c.visual, 0, (asset, file) -> {
            if (token != visualSession || scene != c || popup != null || sceneDismissed) return;
            show(c, asset, file, c.display.optBoolean("loop", true));
            handler.removeCallbacks(sceneTimeout);
            long ms = closeAfterMs(c.display);
            if (ms > 0) handler.postDelayed(sceneTimeout, ms);
        });
    }

    private void showPopup(Cue c, MediaAsset asset, File file) {
        if (popup != null && c.priority < popup.priority) return;
        handler.removeCallbacks(popupTimeout);
        handler.removeCallbacks(sceneTimeout);
        popup = c;
        boolean loop = c.display.optBoolean("loop", false);
        show(c, asset, file, loop);
        long ms = closeAfterMs(c.display);
        if (ms == 0 && !c.staysUntilTapped()) {
            boolean playsOnce = asset != null && "video".equals(asset.type) && !loop;
            ms = playsOnce ? MAX_VIDEO_POPUP_MS : DEFAULT_POPUP_MS;
        }
        if (ms > 0) handler.postDelayed(popupTimeout, ms);
    }

    private void show(Cue c, MediaAsset asset, File file, boolean loop) {
        String url = asset != null ? base.get() + asset.url : null;
        overlay.show(asset, file, url, c.display, loop);
    }

    /** duration_s ya da otomatik kapanan tam ekranda auto_close_s; yoksa 0. */
    private static long closeAfterMs(JSONObject display) {
        double seconds = display.optDouble("duration_s", 0);
        if (seconds <= 0 && "fullscreen".equals(display.optString("layout"))
                && "auto".equals(display.optString("dismiss"))) {
            seconds = display.optDouble("auto_close_s", DEFAULT_POPUP_MS / 1000.0);
        }
        return seconds > 0 ? Math.round(seconds * 1000) : 0;
    }

    private void endPopup() {
        handler.removeCallbacks(popupTimeout);
        popup = null;
        overlay.hide();
        showScene();
    }

    private void hideOverlay() {
        overlay.hide();
    }

    @Override
    public void onVisualTapped() {
        if (popup != null) {
            handler.removeCallbacks(popupTimeout);
            popup = null;
            // Kullanici kontrollere donmek istedi: alttaki tam ekran sahne hemen geri gelmesin.
            if (scene != null && "fullscreen".equals(scene.display.optString("layout"))) sceneDismissed = true;
            overlay.hide();
            showScene();
        } else {
            sceneDismissed = true;
            handler.removeCallbacks(sceneTimeout);
            overlay.hide();
        }
        onTap.run();
    }

    @Override
    public void onVisualEnded(boolean failed) {
        if (popup != null) {
            // Dongusuz video bitti: dokunusla kapanan tam ekranda son kare kalir.
            if (failed || !popup.staysUntilTapped()) endPopup();
        } else if (failed) {
            sceneDismissed = true;
            overlay.hide();
        }
    }

    // ---- Muzik ----

    /** Calan parcayi gecerli sahneye uydurur; dosya henuz yoksa indirilince baslar. */
    private void syncMusic() {
        final MediaAsset wanted = scene == null ? null : scene.music;
        if (wanted == null || wanted.stream) {
            music.stop();
            return;
        }
        if (!music.isPlaying(wanted.sha256)) music.stop();
        resolve(wanted, 0, this::startMusic);
    }

    /** Dosya hazir oldugunda sahne hala bu parcayi istiyorsa calar. */
    private void startMusic(MediaAsset asset, File file) {
        if (scene == null || scene.music == null || !scene.music.sha256.equals(asset.sha256)) return;
        music.play(file, asset.sha256, scene.musicVolume);
    }

    // ---- Ses ----

    private void playAudio(final Cue c, final long deadline) {
        if (c.sound != null && !c.sound.stream) {
            resolve(c.sound, deadline, (asset, file) -> playEffect(asset.sha256, file, deadline));
        }
        if (c.speech != null) {
            final long startAt = SystemClock.elapsedRealtime() + c.speechDelayMs;
            final long latest = deadline + c.speechDelayMs;
            final int token = session;
            resolve(c.speech, latest, (asset, file) -> handler.postDelayed(() -> {
                if (token == session) speak(file, c.priority, latest);
            }, Math.max(0, startAt - SystemClock.elapsedRealtime())));
        }
    }

    /** Yalniz simdi gerekebilecek efektleri bellekte tutar. */
    public void syncSounds(List<MediaAsset> wanted) {
        Set<String> next = new HashSet<>();
        for (MediaAsset a : wanted) next.add(a.sha256);
        wantedSounds = next;
        long now = SystemClock.elapsedRealtime();
        Iterator<Map.Entry<String, Sample>> it = samples.entrySet().iterator();
        while (it.hasNext()) {
            Map.Entry<String, Sample> e = it.next();
            if (!next.contains(e.getKey()) && e.getValue().playUntil < now) {
                pool.unload(e.getValue().id);
                it.remove();
            }
        }
        for (MediaAsset a : wanted) {
            File file = cache.get(a.sha256, a.size);
            if (file != null) load(a.sha256, file);
        }
    }

    /** Onceden indirme tamamlandiginda efekti bellege alir, bekleyen muzigi baslatir. */
    public void onCached(MediaAsset asset, File file) {
        if (wantedSounds.contains(asset.sha256)) load(asset.sha256, file);
        startMusic(asset, file);
    }

    private Sample load(String sha, File file) {
        Sample s = samples.get(sha);
        if (s != null) return s;
        if (pool == null) {
            pool = new SoundPool.Builder()
                    .setMaxStreams(2)
                    .setAudioAttributes(new AudioAttributes.Builder()
                            .setUsage(AudioAttributes.USAGE_MEDIA)
                            .setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION)
                            .build())
                    .build();
            pool.setOnLoadCompleteListener((from, id, status) -> handler.post(() -> onLoaded(from, id, status)));
        }
        s = new Sample();
        s.id = pool.load(file.getAbsolutePath(), 1);
        samples.put(sha, s);
        return s;
    }

    private void onLoaded(SoundPool from, int id, int status) {
        if (from != pool) return;
        Iterator<Sample> it = samples.values().iterator();
        while (it.hasNext()) {
            Sample s = it.next();
            if (s.id != id) continue;
            if (status != 0) {
                it.remove();
                return;
            }
            s.loaded = true;
            if (s.playUntil >= SystemClock.elapsedRealtime()) pool.play(id, 1f, 1f, 1, 0, 1f);
            s.playUntil = 0;
            return;
        }
    }

    private void playEffect(String sha, File file, long deadline) {
        Sample s = load(sha, file);
        if (s.loaded) pool.play(s.id, 1f, 1f, 1, 0, 1f);
        else s.playUntil = deadline;
    }

    private void speak(File file, int priority, final long latest) {
        // Calan daha oncelikli bir konusma kesilmez.
        if (speech != null && priority < speechPriority) return;
        releaseSpeech();
        MediaPlayer p = new MediaPlayer();
        try {
            p.setDataSource(file.getAbsolutePath());
            p.setOnPreparedListener(mp -> {
                if (SystemClock.elapsedRealtime() <= latest) {
                    music.setDucked(true);
                    mp.start();
                } else {
                    releaseSpeech();
                }
            });
            p.setOnCompletionListener(mp -> releaseSpeech());
            p.setOnErrorListener((mp, what, extra) -> {
                releaseSpeech();
                return true;
            });
            p.prepareAsync();
            speech = p;
            speechPriority = priority;
        } catch (IOException | RuntimeException e) {
            p.release();
        }
    }

    private void releaseSpeech() {
        if (speech != null) {
            speech.release();
            speech = null;
        }
        music.setDucked(false);
    }
}
