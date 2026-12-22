package com.example.agv_tablet_ui;

import android.os.Handler;
import android.os.Looper;

import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** Sunucunun REST uclarini arka plan thread'inde cagirir; sonuc ana thread'e doner. */
public class ApiClient {

    /** Cagri sonucu; ikisi de ana (UI) thread'inde calisir. */
    public interface Callback {
        void onSuccess(JSONObject body);

        void onError(String code, String message);
    }

    /** Istek sureleri; arka plan thread'inde cagrilir. */
    public interface Monitor {
        void onRequestStart();

        void onRequestEnd(String path, long durationMs);
    }

    private static final int CONNECT_TIMEOUT_MS = 3000;
    private static final int READ_TIMEOUT_MS = 8000;

    private final Settings settings;
    private final ExecutorService executor = Executors.newSingleThreadExecutor();
    private final Handler main = new Handler(Looper.getMainLooper());

    private volatile Monitor monitor;

    public ApiClient(Settings settings) {
        this.settings = settings;
    }

    public void setMonitor(Monitor value) {
        monitor = value;
    }

    public void mediaConfig(Callback cb) {
        request("GET", "/media/config", null, cb);
    }

    /** Sunucunun ekran metni degisiklikleri: {texts:{anahtar: metin}}. */
    public void uiTexts(Callback cb) {
        request("GET", "/ui/texts", null, cb);
    }

    public void health(Callback cb) {
        request("GET", "/health", null, cb);
    }

    public void status(Callback cb) {
        request("GET", "/status", null, cb);
    }

    public void waypoints(Callback cb) {
        request("GET", "/waypoints", null, cb);
    }

    /** Tek duraklik gorev; gelistirici arayuzu kullanir. */
    public void startMission(String waypointId, Callback cb) {
        startMission(java.util.Collections.singletonList(waypointId), cb);
    }

    /** Verilen sirayla duraklari olan gorev; son tesliminden sonra arac terminale doner. */
    public void startMission(java.util.List<String> waypointIds, Callback cb) {
        JSONObject body = new JSONObject();
        try {
            org.json.JSONArray ids = new org.json.JSONArray();
            for (String id : waypointIds) ids.put(id);
            body.put("waypoint_ids", ids);
        } catch (org.json.JSONException e) {
            cb.onError("bad_request", e.getMessage());
            return;
        }
        request("POST", "/mission/start", body, cb);
    }

    public void stopMission(Callback cb) {
        request("POST", "/mission/stop", null, cb);
    }

    public void confirmPickup(Callback cb) {
        request("POST", "/mission/pickup", null, cb);
    }

    public void acknowledge(Callback cb) {
        request("POST", "/mission/acknowledge", null, cb);
    }

    /** waitingFor: kullanicinin onayladigi adim; sunucu degistiyse reddeder. */
    public void confirmElevator(String waitingFor, Callback cb) {
        JSONObject body = new JSONObject();
        try {
            body.put("waiting_for", waitingFor);
        } catch (org.json.JSONException e) {
            cb.onError("bad_request", e.getMessage());
            return;
        }
        request("POST", "/mission/elevator_confirm", body, cb);
    }

    /** Asansor kapisi beklemesini ayni asansorde bastan baslatir. */
    public void elevatorRetry(Callback cb) {
        request("POST", "/mission/elevator_retry", null, cb);
    }

    /** "Bu asansor kullanilamiyor": manager baska asansor secer. */
    public void elevatorUnavailable(Callback cb) {
        request("POST", "/mission/elevator_unavailable", null, cb);
    }

    /** Thread havuzunu kapatir; Activity onDestroy'da cagrilir. */
    public void shutdown() {
        executor.shutdownNow();
    }

    private void request(final String method, final String path, final JSONObject body, final Callback cb) {
        executor.execute(new Runnable() {
            @Override
            public void run() {
                final Monitor m = monitor;
                final long start = System.nanoTime();
                if (m != null) m.onRequestStart();
                try {
                    final Result r = call(method, path, body);
                    main.post(new Runnable() {
                        @Override
                        public void run() {
                            if (r.error == null) cb.onSuccess(r.json);
                            else cb.onError(r.error, r.message);
                        }
                    });
                } catch (final IOException e) {
                    main.post(new Runnable() {
                        @Override
                        public void run() {
                            cb.onError("network", Texts.errorText("network", e.getMessage()));
                        }
                    });
                } finally {
                    if (m != null) m.onRequestEnd(path, (System.nanoTime() - start) / 1000000L);
                }
            }
        });
    }

    private static class Result {
        JSONObject json;
        String error;
        String message;
    }

    private Result call(String method, String path, JSONObject body) throws IOException {
        HttpURLConnection conn = (HttpURLConnection) new URL(settings.getBaseUrl() + path).openConnection();
        try {
            conn.setRequestMethod(method);
            conn.setConnectTimeout(CONNECT_TIMEOUT_MS);
            conn.setReadTimeout(READ_TIMEOUT_MS);
            conn.setRequestProperty("Accept", "application/json");
            if (body != null) {
                byte[] bytes = body.toString().getBytes(StandardCharsets.UTF_8);
                conn.setDoOutput(true);
                conn.setRequestProperty("Content-Type", "application/json; charset=utf-8");
                conn.setFixedLengthStreamingMode(bytes.length);
                OutputStream out = conn.getOutputStream();
                out.write(bytes);
                out.close();
            }
            int status = conn.getResponseCode();
            InputStream in = status >= 400 ? conn.getErrorStream() : conn.getInputStream();
            String text = in == null ? "" : readAll(in);
            return parse(status, text);
        } finally {
            conn.disconnect();
        }
    }

    private static Result parse(int status, String text) {
        Result r = new Result();
        try {
            r.json = text.isEmpty() ? new JSONObject() : new JSONObject(text);
        } catch (org.json.JSONException e) {
            r.error = "bad_response";
            r.message = "Sunucu cevabı okunamadı (" + status + ")";
            return r;
        }
        if (status >= 400) {
            JSONObject err = r.json.optJSONObject("error");
            r.error = err != null ? err.optString("code", "http_" + status) : "http_" + status;
            String serverMessage = err != null ? err.optString("message", "Hata " + status) : "Hata " + status;
            r.message = Texts.errorText(r.error, serverMessage);
        }
        return r;
    }

    private static String readAll(InputStream in) throws IOException {
        ByteArrayOutputStream buf = new ByteArrayOutputStream();
        byte[] chunk = new byte[1024];
        int n;
        while ((n = in.read(chunk)) > 0) buf.write(chunk, 0, n);
        in.close();
        return new String(buf.toByteArray(), StandardCharsets.UTF_8);
    }
}
