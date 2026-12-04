package com.example.agv_tablet_ui;

import org.json.JSONObject;

/** Sunucudaki bir medya dosyasinin tanimi. */
public final class MediaAsset {
    public final String sha256;
    /** API taban adresine gore yol: /media/files/<sha256> */
    public final String url;
    /** audio, video, image */
    public final String type;
    /** sound, speech, music, visual; bilinmiyorsa bos. */
    public final String role;
    public final long size;
    /** Onbellege alinmaz, agdan akisla oynatilir. */
    public final boolean stream;

    public MediaAsset(String sha256, String url, String type, String role, long size, boolean stream) {
        this.sha256 = sha256;
        this.url = url;
        this.type = type;
        this.role = role;
        this.size = size;
        this.stream = stream;
    }

    /** Ozet dosya adi olarak kullanildigi icin bicimi denetlenir; gecersiz kayitta null doner. */
    public static MediaAsset fromJson(JSONObject o) {
        if (o == null) return null;
        String sha = o.optString("sha256", "");
        String url = o.optString("url", "");
        long size = o.optLong("size", 0);
        if (!sha.matches("[0-9a-f]{64}") || !url.equals("/media/files/" + sha) || size <= 0) return null;
        return new MediaAsset(sha, url, o.optString("type", ""), o.optString("role", ""), size,
                "stream".equals(o.optString("delivery", "cache")));
    }
}
