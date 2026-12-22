package com.example.agv_tablet_ui;

import android.app.Activity;
import android.app.AlertDialog;
import android.os.Bundle;
import android.view.WindowManager;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONException;
import org.json.JSONObject;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Gelistirme sayfasi: sunucu adresi, baglanti denemesi, canli olay gunlugu, ham durum,
 * tum noktalar ve elle komutlar. Yeni bolum eklemek icin layout'a bir blok, buraya bir metot yeterli.
 */
public class DevActivity extends Activity implements EventStream.Listener {

    public static final String EXTRA_FIRST_RUN = "first_run";
    private static final int MAX_LOG_LINES = 200;

    private Settings settings;
    private ApiClient api;
    private EventStream stream;
    private boolean firstRun;

    private EditText etServer;
    private TextView tvHealth;
    private TextView tvRaw;
    private TextView tvLog;
    private CheckBox cbHideNoise;
    private LinearLayout listWaypoints;
    private CheckBox cbMediaMuted;
    private TextView tvMedia;
    /** Sunucudan en son ogrenilen medya durumu. */
    private String serverMedia = "bilinmiyor";

    private final List<String> logLines = new ArrayList<>();
    private final SimpleDateFormat timeFormat = new SimpleDateFormat("HH:mm:ss", Locale.getDefault());

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_dev);
        getWindow().setSoftInputMode(WindowManager.LayoutParams.SOFT_INPUT_STATE_HIDDEN);
        firstRun = getIntent().getBooleanExtra(EXTRA_FIRST_RUN, false);

        settings = new Settings(this);
        api = new ApiClient(settings);
        stream = new EventStream(settings, this);

        etServer = findViewById(R.id.etServer);
        tvHealth = findViewById(R.id.tvHealth);
        tvRaw = findViewById(R.id.tvRaw);
        tvLog = findViewById(R.id.tvLog);
        cbHideNoise = findViewById(R.id.cbHideNoise);
        listWaypoints = findViewById(R.id.listWaypoints);
        cbMediaMuted = findViewById(R.id.cbMediaMuted);
        tvMedia = findViewById(R.id.tvMedia);

        cbMediaMuted.setChecked(settings.isMediaMuted());
        cbMediaMuted.setOnCheckedChangeListener((v, checked) -> {
            settings.setMediaMuted(checked);
            MediaGate.get().setMuted(checked);
            showMedia();
        });
        findViewById(R.id.btnMediaRefresh).setOnClickListener(v -> loadMedia());
        findViewById(R.id.btnMediaClear).setOnClickListener(v -> {
            new MediaCache(MediaManager.cacheDir(this)).clear();
            showMedia();
        });
        etServer.setText(settings.getAddress());
        findViewById(R.id.btnBack).setOnClickListener(v -> finish());
        findViewById(R.id.btnSave).setOnClickListener(v -> saveAddress());
        findViewById(R.id.btnTest).setOnClickListener(v -> testConnection());
        findViewById(R.id.btnDevCancel).setOnClickListener(v -> sendCancel());
        findViewById(R.id.btnDevAck).setOnClickListener(v -> sendAcknowledge());
        findViewById(R.id.btnRaw).setOnClickListener(v -> loadRaw());
        findViewById(R.id.btnWaypoints).setOnClickListener(v -> loadWaypoints());
        findViewById(R.id.btnClearLog).setOnClickListener(v -> {
            logLines.clear();
            tvLog.setText("");
        });
    }

    @Override
    protected void onStart() {
        super.onStart();
        if (settings.isConfigured()) {
            stream.start();
            loadRaw();
            loadWaypoints();
            loadMedia();
        }
    }

    @Override
    protected void onStop() {
        super.onStop();
        stream.stop();
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        api.shutdown();
    }

    // ---- Sunucu adresi ----

    private void saveAddress() {
        String saved = settings.saveAddress(etServer.getText().toString());
        etServer.setText(saved);
        toast("Kaydedildi: " + saved);
        if (firstRun) {
            finish();
            return;
        }
        stream.stop();
        stream.start();
        loadRaw();
        loadWaypoints();
    }

    private void testConnection() {
        // Denemeden once yazilan adresi kaydet; ApiClient adresi Settings'ten okur.
        settings.saveAddress(etServer.getText().toString());
        tvHealth.setText("Deneniyor...");
        tvHealth.setTextColor(Texts.GREY);
        api.health(new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                boolean ros = body.optBoolean("ros_connected", false);
                tvHealth.setText("Sunucu çalışıyor. ROS: " + (ros ? "bağlı" : "BAĞLI DEĞİL"));
                tvHealth.setTextColor(ros ? Texts.GREEN : Texts.ORANGE);
            }

            @Override
            public void onError(String code, String message) {
                tvHealth.setText("Hata: " + message);
                tvHealth.setTextColor(Texts.RED);
            }
        });
    }

    // ---- Elle komutlar ----

    private void sendCancel() {
        api.stopMission(simpleResult("İptal gönderildi"));
    }

    private void sendAcknowledge() {
        api.acknowledge(simpleResult("Onay gönderildi"));
    }

    private ApiClient.Callback simpleResult(final String okText) {
        return new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                toast(body.optBoolean("success", true) ? okText : body.optString("message", okText));
            }

            @Override
            public void onError(String code, String message) {
                toast(message);
            }
        };
    }

    // ---- Ham durum ----

    private void loadRaw() {
        api.status(new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                try {
                    tvRaw.setText(body.toString(2));
                } catch (JSONException e) {
                    tvRaw.setText(body.toString());
                }
            }

            @Override
            public void onError(String code, String message) {
                tvRaw.setText("Hata: " + message);
            }
        });
    }

    // ---- Noktalar ----

    private void loadWaypoints() {
        api.waypoints(new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                try {
                    List<Waypoint> all = Waypoint.listFromJson(body);
                    Waypoint.sortNatural(all);
                    showWaypoints(all);
                } catch (JSONException e) {
                    toast("Nokta listesi okunamadı");
                }
            }

            @Override
            public void onError(String code, String message) {
                listWaypoints.removeAllViews();
                listWaypoints.addView(rowText("Hata: " + message));
            }
        });
    }

    private void showWaypoints(List<Waypoint> all) {
        listWaypoints.removeAllViews();
        if (all.isEmpty()) {
            listWaypoints.addView(rowText("Nokta yok"));
            return;
        }
        for (final Waypoint w : all) {
            TextView row = rowText(String.format(Locale.US, "%s  [%s]  %s  Kat %s\n   x=%.2f  y=%.2f  yaw=%.2f",
                    w.name, w.type, w.id, w.floor.isEmpty() ? "?" : w.floor, w.x, w.y, w.yaw));
            row.setOnLongClickListener(v -> {
                confirmGoto(w);
                return true;
            });
            listWaypoints.addView(row);
        }
    }

    private TextView rowText(String text) {
        TextView tv = new TextView(this);
        tv.setText(text);
        tv.setTextSize(14);
        tv.setTextColor(0xFF212121);
        int pad = Math.round(10 * getResources().getDisplayMetrics().density);
        tv.setPadding(pad, pad, pad, pad);
        return tv;
    }

    private void confirmGoto(final Waypoint w) {
        new AlertDialog.Builder(this)
                .setTitle("Bu noktaya git")
                .setMessage(w.name + " (" + w.id + ") için tek duraklı görev başlayacak (teslimden sonra terminale döner). Güvenli alanda mısınız, e-stop elinizde mi?")
                .setPositiveButton("Git", (d, which) -> api.startMission(w.id, simpleResult("Görev gönderildi")))
                .setNegativeButton("Vazgeç", null)
                .show();
    }

    // ---- Medya ----

    private void loadMedia() {
        api.mediaConfig(new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                serverMedia = body.optBoolean("enabled", false) ? "açık" : "kapalı";
                showMedia();
            }

            @Override
            public void onError(String code, String message) {
                serverMedia = "not_found".equals(code) ? "desteklemiyor" : "bilinmiyor";
                showMedia();
            }
        });
    }

    private void showMedia() {
        MediaGate gate = MediaGate.get();
        long suspended = gate.suspendRemainingS();
        double usedMb = new MediaCache(MediaManager.cacheDir(this)).usedBytes() / (1024.0 * 1024.0);
        tvMedia.setText("Sunucu: " + serverMedia
                + "\nTablet: " + (settings.isMediaMuted() ? "kapalı" : "açık")
                + "\nÖnbellek: " + String.format(Locale.getDefault(), "%.1f MB", usedMb)
                + "\nAğ askıda: " + (suspended > 0
                ? "evet, " + suspended + " sn (" + gate.suspendReason() + ")" : "hayır"));
    }

    // ---- EventStream.Listener (olay gunlugu) ----

    @Override
    public void onConnected() {
        addLog("-- bağlandı --");
    }

    @Override
    public void onDisconnected() {
        addLog("-- bağlantı koptu --");
    }

    @Override
    public void onEvent(String name, JSONObject data) {
        if ("media_config".equals(name)) {
            serverMedia = data.optBoolean("enabled", false) ? "açık" : "kapalı";
            showMedia();
        }
        boolean noise = "pose".equals(name) || "battery".equals(name);
        if (noise && cbHideNoise.isChecked()) return;
        String text = data.toString();
        if (text.length() > 300) text = text.substring(0, 300) + "...";
        addLog(name + " " + text);
    }

    private void addLog(String line) {
        logLines.add(0, timeFormat.format(new Date()) + "  " + line);
        while (logLines.size() > MAX_LOG_LINES) logLines.remove(logLines.size() - 1);
        StringBuilder sb = new StringBuilder();
        for (String l : logLines) sb.append(l).append('\n');
        tvLog.setText(sb.toString());
    }

    private void toast(String text) {
        Toast.makeText(this, text, Toast.LENGTH_LONG).show();
    }
}
