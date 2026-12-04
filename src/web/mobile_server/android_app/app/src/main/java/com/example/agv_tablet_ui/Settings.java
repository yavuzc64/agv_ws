package com.example.agv_tablet_ui;

import android.content.Context;
import android.content.SharedPreferences;

/** Sunucu adresini telefonda saklar. */
public class Settings {
    public static final String DEFAULT_ADDRESS = "192.168.1.14:8095";
    private static final String DEFAULT_PORT = "8095";
    private static final String PREFS = "agv_kargo";
    private static final String KEY_SERVER = "server";
    private static final String KEY_MEDIA_MUTED = "media_muted";

    private final SharedPreferences prefs;

    public Settings(Context context) {
        prefs = context.getApplicationContext().getSharedPreferences(PREFS, Context.MODE_PRIVATE);
    }

    /** Adres daha once kaydedildi mi (ilk acilis denetimi). */
    public boolean isConfigured() {
        return prefs.contains(KEY_SERVER);
    }

    /** Kayitli "ip:port" adresi; yoksa varsayilan. */
    public String getAddress() {
        String a = prefs.getString(KEY_SERVER, DEFAULT_ADDRESS);
        // Eski surumden kayitli 8090 artik gelistirici arayuzunun portudur.
        return a.endsWith(":8090") ? a.substring(0, a.length() - 4) + DEFAULT_PORT : a;
    }

    /** Adresi duzeltip kaydeder ("http://" ve sondaki "/" atilir, port yoksa 8095 eklenir). */
    public String saveAddress(String raw) {
        String a = raw.trim();
        if (a.startsWith("http://")) a = a.substring(7);
        while (a.endsWith("/")) a = a.substring(0, a.length() - 1);
        if (!a.contains(":")) a = a + ":" + DEFAULT_PORT;
        prefs.edit().putString(KEY_SERVER, a).apply();
        return a;
    }

    /** Bu tablette medya (ses/gorsel) kapatildi mi. */
    public boolean isMediaMuted() {
        return prefs.getBoolean(KEY_MEDIA_MUTED, false);
    }

    public void setMediaMuted(boolean muted) {
        prefs.edit().putBoolean(KEY_MEDIA_MUTED, muted).apply();
    }

    /** REST taban adresi, ornegin http://192.168.1.14:8095/api/v1. */
    public String getBaseUrl() {
        return "http://" + getAddress() + "/api/v1";
    }
}
