package com.example.agv_tablet_ui;

import java.util.concurrent.atomic.AtomicInteger;

/**
 * Medyanin acik/kapali durumunu tek yerde tutar. Asil karar sunucudadir; tablet yalniz
 * kapatabilir. Ag zorlaninca indirme ve akis gecici durdurulur (onbellektekiler oynamaya devam eder).
 * Sunucudan ayar gelene kadar medya KAPALI sayilir.
 */
public final class MediaGate {

    private static final MediaGate INSTANCE = new MediaGate();

    /** Gorev baslatma, ROS'un hedefi kabul etmesini bekler; suresi ag hizini gostermez. */
    private static final String SLOW_BY_DESIGN = "/mission/start";

    public static MediaGate get() {
        return INSTANCE;
    }

    private volatile boolean serverEnabled = false;
    private volatile boolean muted = false;
    private volatile boolean connected = false;
    private volatile long cacheLimit = 0;
    private volatile int maxKbPerS = 0;
    private volatile boolean autoSuspend = true;
    private volatile int commandMs = 1500;
    private volatile int minKbPerS = 20;
    private volatile int suspendS = 120;
    private volatile long suspendedUntilMs = 0;
    private volatile String suspendReason = "";
    private volatile Runnable onSuspend;
    private final AtomicInteger commands = new AtomicInteger();

    MediaGate() {
    }

    private static long nowMs() {
        return System.nanoTime() / 1000000L;
    }

    /** Sunucunun media_config ayarlarini uygular. */
    public void applyConfig(boolean enabled, long cacheLimitBytes, int maxDownloadKbPerS,
                            boolean autoSuspendEnabled, int slowCommandMs, int slowKbPerS, int suspendSeconds) {
        serverEnabled = enabled;
        cacheLimit = cacheLimitBytes;
        maxKbPerS = maxDownloadKbPerS;
        autoSuspend = autoSuspendEnabled;
        commandMs = slowCommandMs;
        minKbPerS = slowKbPerS;
        suspendS = suspendSeconds;
        if (!autoSuspendEnabled) suspendedUntilMs = 0;
    }

    /** Sunucu ayari artik bilinmiyor (uygulama arka plana gecti). */
    public void resetServer() {
        serverEnabled = false;
        connected = false;
    }

    public void setMuted(boolean value) {
        muted = value;
    }

    public void setConnected(boolean value) {
        connected = value;
    }

    public void setOnSuspend(Runnable callback) {
        onSuspend = callback;
    }

    public boolean serverEnabled() {
        return serverEnabled;
    }

    public boolean muted() {
        return muted;
    }

    /** Icerik oynatilabilir/gosterilebilir mi. */
    public boolean enabled() {
        return serverEnabled && !muted;
    }

    /** Medya icin ag kullanilabilir mi (indirme, akis). */
    public boolean networkAllowed() {
        return enabled() && connected && suspendRemainingS() == 0;
    }

    /** Bir REST komutu surerken indirme bekler. */
    public boolean downloadsPaused() {
        return commands.get() > 0;
    }

    public long cacheLimit() {
        return cacheLimit;
    }

    public int maxKbPerS() {
        return maxKbPerS;
    }

    public int minKbPerS() {
        return minKbPerS;
    }

    public long suspendRemainingS() {
        long left = suspendedUntilMs - nowMs();
        return suspendedUntilMs == 0 || left <= 0 ? 0 : (left + 999) / 1000;
    }

    public String suspendReason() {
        return suspendReason;
    }

    /** Ag kullanimini sunucunun belirledigi sure boyunca durdurur. */
    public void suspend(String reason) {
        if (!autoSuspend || !serverEnabled || suspendS <= 0) return;
        suspendReason = reason;
        suspendedUntilMs = nowMs() + suspendS * 1000L;
        Runnable callback = onSuspend;
        if (callback != null) callback.run();
    }

    public void commandStarted() {
        commands.incrementAndGet();
    }

    public void commandFinished(String path, long durationMs) {
        commands.decrementAndGet();
        if (!SLOW_BY_DESIGN.equals(path) && durationMs > commandMs) suspend("yavaş komut");
    }
}
