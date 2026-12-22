package com.example.agv_tablet_ui;

import android.media.MediaPlayer;

import java.io.File;
import java.io.IOException;

/**
 * Sahne boyunca basa sararak calan tek muzik/ritim parcasi. Konusma sirasinda sesi kisilir.
 * Tum metotlar ana thread'den cagrilir.
 */
final class MusicPlayer {

    /** Konusma surerken muzik seviyesinin carpani. */
    private static final float DUCK = 0.25f;

    private MediaPlayer player;
    private String sha;
    private float volume = 1f;
    private boolean ducked = false;

    /** Ayni dosya zaten calityorsa bastan baslatmaz, yalniz seviyeyi gunceller. */
    void play(File file, String key, float level) {
        volume = level;
        if (player != null && key.equals(sha)) {
            applyVolume();
            return;
        }
        stop();
        MediaPlayer p = new MediaPlayer();
        try {
            p.setDataSource(file.getAbsolutePath());
            p.setLooping(true);
            p.setOnPreparedListener(mp -> {
                if (mp == player) mp.start();
            });
            p.setOnErrorListener((mp, what, extra) -> {
                if (mp == player) stop();
                return true;
            });
            player = p;
            sha = key;
            applyVolume();
            p.prepareAsync();
        } catch (IOException | RuntimeException e) {
            p.release();
            player = null;
            sha = null;
        }
    }

    boolean isPlaying(String key) {
        return player != null && key.equals(sha);
    }

    void setDucked(boolean value) {
        ducked = value;
        applyVolume();
    }

    void stop() {
        if (player != null) {
            player.release();
            player = null;
        }
        sha = null;
    }

    private void applyVolume() {
        if (player == null) return;
        float v = ducked ? volume * DUCK : volume;
        player.setVolume(v, v);
    }
}
