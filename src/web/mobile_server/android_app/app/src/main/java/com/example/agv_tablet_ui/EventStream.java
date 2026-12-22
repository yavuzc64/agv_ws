package com.example.agv_tablet_ui;

import android.os.Handler;
import android.os.Looper;

import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;

/**
 * Sunucunun SSE akisini (GET /events) dinler; kopunca 2 sn sonra kendiliginden yeniden baglanir.
 * Olaylar ana (UI) thread'inde iletilir. stop() sonrasi eski oturumdan olay gelmez.
 */
public class EventStream {

    public interface Listener {
        void onConnected();

        void onEvent(String name, JSONObject data);

        void onDisconnected();
    }

    private static final int CONNECT_TIMEOUT_MS = 3000;
    // Sunucu 10 sn'de bir ": ping" yollar; 30 sn sessizlik = kopma.
    private static final int READ_TIMEOUT_MS = 30000;
    private static final int RETRY_DELAY_MS = 2000;

    private final Settings settings;
    private final Listener listener;
    private final Handler main = new Handler(Looper.getMainLooper());

    /** Gecerli oturumun belirteci; stop() null yapar, eski thread kendiliginden biter. */
    private volatile Object activeSession;
    private volatile HttpURLConnection current;

    public EventStream(Settings settings, Listener listener) {
        this.settings = settings;
        this.listener = listener;
    }

    /** Dinlemeyi baslatir; zaten calisiyorsa bir sey yapmaz. */
    public synchronized void start() {
        if (activeSession != null) return;
        final Object session = new Object();
        activeSession = session;
        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                loop(session);
            }
        }, "agv-sse");
        t.setDaemon(true);
        t.start();
    }

    /** Dinlemeyi durdurur ve acik baglantiyi keser. */
    public synchronized void stop() {
        activeSession = null;
        final HttpURLConnection c = current;
        if (c != null) {
            // Ana thread'de ag islemi yapmamak icin kapatma ayri thread'de.
            new Thread(new Runnable() {
                @Override
                public void run() {
                    c.disconnect();
                }
            }).start();
        }
    }

    private boolean isActive(Object session) {
        return activeSession == session;
    }

    private void loop(Object session) {
        while (isActive(session)) {
            boolean[] live = {false};
            try {
                readOnce(session, live);
            } catch (IOException e) {
                // Kopma ya da zaman asimi; asagida yeniden denenir.
            }
            if (live[0]) postDisconnected(session);
            if (!isActive(session)) break;
            try {
                Thread.sleep(RETRY_DELAY_MS);
            } catch (InterruptedException e) {
                break;
            }
        }
    }

    /** Bir baglanti omru boyunca okur; baglanti kurulunca live[0] true olur. */
    private void readOnce(Object session, boolean[] live) throws IOException {
        HttpURLConnection conn = (HttpURLConnection) new URL(settings.getBaseUrl() + "/events").openConnection();
        current = conn;
        try {
            conn.setConnectTimeout(CONNECT_TIMEOUT_MS);
            conn.setReadTimeout(READ_TIMEOUT_MS);
            conn.setRequestProperty("Accept", "text/event-stream");
            if (conn.getResponseCode() != 200) return;
            live[0] = true;
            postConnected(session);
            BufferedReader reader = new BufferedReader(
                    new InputStreamReader(conn.getInputStream(), StandardCharsets.UTF_8));
            String name = "message";
            StringBuilder data = new StringBuilder();
            String line;
            while (isActive(session) && (line = reader.readLine()) != null) {
                if (line.isEmpty()) {
                    if (data.length() > 0) postEvent(session, name, data.toString());
                    name = "message";
                    data.setLength(0);
                } else if (line.startsWith("event:")) {
                    name = line.substring(6).trim();
                } else if (line.startsWith("data:")) {
                    if (data.length() > 0) data.append('\n');
                    data.append(line.substring(5).trim());
                }
                // ":" ile baslayan satirlar canlilik sinyalidir, yok sayilir.
            }
        } finally {
            current = null;
            conn.disconnect();
        }
    }

    private void postConnected(final Object session) {
        main.post(new Runnable() {
            @Override
            public void run() {
                if (isActive(session)) listener.onConnected();
            }
        });
    }

    private void postDisconnected(final Object session) {
        main.post(new Runnable() {
            @Override
            public void run() {
                if (isActive(session)) listener.onDisconnected();
            }
        });
    }

    private void postEvent(final Object session, final String name, String json) {
        final JSONObject obj;
        try {
            obj = new JSONObject(json);
        } catch (JSONException e) {
            return;
        }
        main.post(new Runnable() {
            @Override
            public void run() {
                if (isActive(session)) listener.onEvent(name, obj);
            }
        });
    }
}
