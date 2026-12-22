package com.example.agv_tablet_ui;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Context;
import android.content.Intent;
import android.graphics.Rect;
import android.media.AudioManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.text.Editable;
import android.text.TextWatcher;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowManager;
import android.view.inputmethod.InputMethodManager;
import android.widget.BaseAdapter;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.ListView;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Kargocu ekrani: oda ara ve sec, gorevi baslat, gorev boyunca durumu izle, iptal et. */
public class MainActivity extends Activity implements EventStream.Listener {

    private static final int PENDING_TIMEOUT_MS = 8000;
    private static final int RESULT_BANNER_MS = 8000;
    private static final int RECENT_CANCEL_MS = 15000;

    private final Handler handler = new Handler(Looper.getMainLooper());
    private final VehicleStatus status = new VehicleStatus();

    private Settings settings;
    private ApiClient api;
    private EventStream stream;
    private MediaManager media;

    private List<Waypoint> goals = new ArrayList<>();
    private final List<Waypoint> shown = new ArrayList<>();
    private WaypointAdapter adapter;
    private String selectedId = null;
    private String emptyMessage = "Nokta bulunamadı\n(Yenilemek için dokunun)";

    private boolean connected = false;
    private boolean devPromptShown = false;
    /** Baslat basildi, arac henuz gorev durumuna gecmedi. */
    private boolean startPending = false;
    private String activeTargetName = null;
    private long userCancelAtMs = 0;
    private String resultBanner = null;
    private int resultColor = Texts.GREY;

    private TextView tvConnection;
    private TextView tvBattery;
    private TextView tvMode;
    private TextView tvBanner;
    private View pickLayout;
    private View taskLayout;
    private EditText etSearch;
    private ListView lvWaypoints;
    private TextView tvEmpty;
    private TextView tvSelected;
    private TextView tvHint;
    private Button btnStart;
    private TextView tvTaskTarget;
    private TextView tvTaskState;
    private TextView tvTaskMessage;
    private TextView tvTaskFloor;
    private TextView tvTaskDistance;
    private TextView tvTaskPose;
    private Button btnAck;
    private Button btnCancel;
    private Button btnPickup;
    private Button btnElevator;
    /** Acik onay pencereleri; sorduklari durum degisince kapatilir. */
    private AlertDialog elevatorDialog;
    private String elevatorDialogFor = "";
    private AlertDialog helpDialog;
    private View topBar;
    private TextView btnMedia;
    private FrameLayout mediaOverlay;
    private View mediaPanel;

    private final Runnable pendingTimeout = new Runnable() {
        @Override
        public void run() {
            startPending = false;
            render();
        }
    };

    private final Runnable clearResultBanner = new Runnable() {
        @Override
        public void run() {
            resultBanner = null;
            render();
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);

        settings = new Settings(this);
        api = new ApiClient(settings);
        stream = new EventStream(settings, this);
        bindViews();
        setVolumeControlStream(AudioManager.STREAM_MUSIC);
        media = new MediaManager(this, settings, mediaOverlay, new ScreenAnchors(), this::renderMediaButton);
        api.setMonitor(media.commandMonitor());
        btnMedia.setOnClickListener(v -> media.setMuted(!media.muted()));
        // Duzen her degistiginde (klavye, gorev paneli) gorsel katman yeniden konumlanir.
        findViewById(R.id.contentRoot).addOnLayoutChangeListener(
                (v, l, t, r, b, ol, ot, or, ob) -> media.relayout());

        adapter = new WaypointAdapter();
        lvWaypoints.setAdapter(adapter);
        lvWaypoints.setOnItemClickListener((parent, view, position, id) -> {
            selectedId = shown.get(position).id;
            adapter.notifyDataSetChanged();
            hideKeyboard();
            render();
        });
        etSearch.addTextChangedListener(new TextWatcher() {
            @Override
            public void beforeTextChanged(CharSequence s, int start, int count, int after) {
            }

            @Override
            public void onTextChanged(CharSequence s, int start, int before, int count) {
            }

            @Override
            public void afterTextChanged(Editable s) {
                applyFilter();
            }
        });
        tvEmpty.setOnClickListener(v -> loadWaypoints());
        btnStart.setOnClickListener(v -> confirmStart());
        btnCancel.setOnClickListener(v -> cancelMission());
        btnAck.setOnClickListener(v -> confirmAcknowledge());
        btnPickup.setOnClickListener(v -> confirmPickup());
        btnElevator.setOnClickListener(v -> confirmElevator());
        findViewById(R.id.btnDev).setOnClickListener(v -> openDev(false));
        render();
    }

    private void bindViews() {
        tvConnection = findViewById(R.id.tvConnection);
        tvBattery = findViewById(R.id.tvBattery);
        tvMode = findViewById(R.id.tvMode);
        tvBanner = findViewById(R.id.tvBanner);
        pickLayout = findViewById(R.id.pickLayout);
        taskLayout = findViewById(R.id.taskLayout);
        etSearch = findViewById(R.id.etSearch);
        lvWaypoints = findViewById(R.id.lvWaypoints);
        tvEmpty = findViewById(R.id.tvEmpty);
        tvSelected = findViewById(R.id.tvSelected);
        tvHint = findViewById(R.id.tvHint);
        btnStart = findViewById(R.id.btnStart);
        tvTaskTarget = findViewById(R.id.tvTaskTarget);
        tvTaskState = findViewById(R.id.tvTaskState);
        tvTaskMessage = findViewById(R.id.tvTaskMessage);
        tvTaskFloor = findViewById(R.id.tvTaskFloor);
        tvTaskDistance = findViewById(R.id.tvTaskDistance);
        tvTaskPose = findViewById(R.id.tvTaskPose);
        btnAck = findViewById(R.id.btnAck);
        btnCancel = findViewById(R.id.btnCancel);
        btnPickup = findViewById(R.id.btnPickup);
        btnElevator = findViewById(R.id.btnElevator);
        topBar = findViewById(R.id.topBar);
        btnMedia = findViewById(R.id.btnMedia);
        mediaOverlay = findViewById(R.id.mediaOverlay);
        mediaPanel = findViewById(R.id.mediaPanel);
    }

    @Override
    protected void onStart() {
        super.onStart();
        if (!settings.isConfigured() && !devPromptShown) {
            // Ilk acilista adres sorulur; geri basilirsa varsayilan adresle devam edilir.
            devPromptShown = true;
            openDev(true);
            return;
        }
        stream.start();
        loadWaypoints();
    }

    @Override
    protected void onStop() {
        super.onStop();
        stream.stop();
        media.stop();
        handler.removeCallbacksAndMessages(null);
        connected = false;
        startPending = false;
        resultBanner = null;
        render();
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        api.shutdown();
        media.shutdown();
    }

    private void openDev(boolean firstRun) {
        Intent i = new Intent(this, DevActivity.class);
        i.putExtra(DevActivity.EXTRA_FIRST_RUN, firstRun);
        startActivity(i);
    }

    // ---- EventStream.Listener ----

    @Override
    public void onConnected() {
        connected = true;
        media.onConnected();
        // Kopukken harita degismis olabilir; sunucu listeyi yeni baglantida kendiliginden yollamaz.
        loadWaypoints();
        loadUiTexts();
        render();
    }

    @Override
    public void onDisconnected() {
        connected = false;
        media.onDisconnected();
        render();
    }

    @Override
    public void onEvent(String name, JSONObject data) {
        if (MediaManager.isMediaEvent(name)) {
            media.onEvent(name, data);
            return;
        }
        if ("waypoints".equals(name)) {
            loadWaypoints();
            return;
        }
        if ("mission_result".equals(name)) {
            onMissionResult(data.optString("status", ""));
            return;
        }
        status.applyEvent(name, data);
        if (("state".equals(name) || "snapshot".equals(name)) && status.isTaskActive()) {
            startPending = false;
            handler.removeCallbacks(pendingTimeout);
        }
        render();
    }

    private void onMissionResult(String resultStatus) {
        startPending = false;
        handler.removeCallbacks(pendingTimeout);
        boolean userCancelled = System.currentTimeMillis() - userCancelAtMs < RECENT_CANCEL_MS;
        boolean success = "SUCCEEDED".equals(resultStatus);
        resultBanner = Texts.resultText(resultStatus, userCancelled);
        resultColor = success ? Texts.GREEN : (userCancelled ? Texts.ORANGE : Texts.RED);
        if (success || userCancelled) {
            selectedId = null;
            etSearch.setText("");
            adapter.notifyDataSetChanged();
        }
        activeTargetName = null;
        status.missionName = "";
        status.resetDistance();
        handler.removeCallbacks(clearResultBanner);
        handler.postDelayed(clearResultBanner, RESULT_BANNER_MS);
        render();
    }

    // ---- Komutlar ----

    private Waypoint selectedWaypoint() {
        if (selectedId == null) return null;
        for (Waypoint w : goals) {
            if (w.id.equals(selectedId)) return w;
        }
        return null;
    }

    private void confirmStart() {
        final Waypoint w = selectedWaypoint();
        if (w == null) return;
        new AlertDialog.Builder(this)
                .setTitle("Aracı hedefe gönder")
                .setMessage(w.name + " için araç hareket edecek.\n\nKargo araca yerleştirildi mi?")
                .setPositiveButton("Evet, gönder", (d, which) -> startMission(w))
                .setNegativeButton("Hayır, vazgeç", null)
                .show();
    }

    private void startMission(final Waypoint w) {
        startPending = true;
        activeTargetName = w.name;
        resultBanner = null;
        status.resetDistance();
        handler.removeCallbacks(pendingTimeout);
        handler.postDelayed(pendingTimeout, PENDING_TIMEOUT_MS);
        render();
        api.startMission(w.id, new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                // Durum akisi gorev durumunu getirecek; burada beklemek yeterli.
            }

            @Override
            public void onError(String code, String message) {
                startPending = false;
                activeTargetName = null;
                handler.removeCallbacks(pendingTimeout);
                toast(message);
                render();
            }
        });
    }

    private void cancelMission() {
        userCancelAtMs = System.currentTimeMillis();
        api.stopMission(new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                startPending = false;
                handler.removeCallbacks(pendingTimeout);
                if (!body.optBoolean("success", true)) {
                    userCancelAtMs = 0;
                    toast("İptal edilecek görev yok");
                }
                render();
            }

            @Override
            public void onError(String code, String message) {
                userCancelAtMs = 0;
                toast("İptal edilemedi: " + message);
            }
        });
    }

    private void confirmAcknowledge() {
        helpDialog = new AlertDialog.Builder(this)
                .setTitle("Yardım çağrısını kapat")
                .setMessage("Aracın yanına gidip kontrol ettiniz mi? Onaylarsanız araç yeniden denemeye başlar.")
                .setPositiveButton("Kontrol ettim, devam etsin", (d, which) -> api.acknowledge(new ApiClient.Callback() {
                    @Override
                    public void onSuccess(JSONObject body) {
                        toast(body.optBoolean("success", true)
                                ? "Onaylandı" : "Onaylanacak açık bir yardım çağrısı yok");
                    }

                    @Override
                    public void onError(String code, String message) {
                        toast(message);
                    }
                }))
                .setNegativeButton("Vazgeç", null)
                .show();
    }

    private void confirmPickup() {
        setEnabledLook(btnPickup, false);
        api.confirmPickup(new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                status.applyEvent("pickup", body);
                render();
            }

            @Override
            public void onError(String code, String message) {
                toast("Onaylanamadı: " + message);
                render();
            }
        });
    }

    private void confirmElevator() {
        final String waitingFor = status.elevatorWaiting;
        if (waitingFor.isEmpty()) return;
        final String floor = status.elevatorTargetFloor;
        final String label = Texts.elevatorConfirmText(waitingFor, floor);
        elevatorDialogFor = waitingFor;
        elevatorDialog = new AlertDialog.Builder(this)
                .setTitle("Asansör onayı")
                .setMessage(label.replace("\n", ": ") + "\n\nOnaylarsanız araç hareket edecek.")
                .setPositiveButton("Onayla, araç hareket etsin", (d, which) -> sendElevatorConfirm(waitingFor))
                .setNegativeButton("Vazgeç", null)
                .show();
    }

    private void sendElevatorConfirm(String waitingFor) {
        api.confirmElevator(waitingFor, new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                toast("Onaylandı");
            }

            @Override
            public void onError(String code, String message) {
                toast(message);
            }
        });
    }

    /** Sorulan durum gectiyse pencere kapatilir: eski onay sonraki adimi baslatmamali. */
    private void dismissStaleDialogs() {
        if (elevatorDialog != null && (!connected || status.needsHelp()
                || !status.elevatorWaiting.equals(elevatorDialogFor))) {
            elevatorDialog.dismiss();
            elevatorDialog = null;
        }
        if (helpDialog != null && (!connected || !status.needsHelp())) {
            helpDialog.dismiss();
            helpDialog = null;
        }
    }

    /** Sunucunun degistirdigi ekran metinlerini alir; eski sunucuda yerlesik metinler kalir. */
    private void loadUiTexts() {
        api.uiTexts(new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                Texts.setOverrides(body.optJSONObject("texts"));
                render();
            }

            @Override
            public void onError(String code, String message) {
                Texts.setOverrides(null);
            }
        });
    }

    // ---- Nokta listesi ----

    private void loadWaypoints() {
        api.waypoints(new ApiClient.Callback() {
            @Override
            public void onSuccess(JSONObject body) {
                try {
                    goals = Waypoint.onlyGoals(Waypoint.listFromJson(body));
                    Waypoint.sortNatural(goals);
                } catch (JSONException e) {
                    toast("Nokta listesi okunamadı");
                }
                applyFilter();
            }

            @Override
            public void onError(String code, String message) {
                emptyMessage = message + "\n(Yenilemek için dokunun)";
                applyFilter();
            }
        });
    }

    private void applyFilter() {
        shown.clear();
        shown.addAll(Waypoint.filter(goals, etSearch.getText().toString()));
        adapter.notifyDataSetChanged();
        tvEmpty.setText(goals.isEmpty() ? emptyMessage : "Eşleşen oda yok");
        tvEmpty.setVisibility(shown.isEmpty() ? View.VISIBLE : View.GONE);
    }

    // ---- Cizim ----

    private void render() {
        dismissStaleDialogs();
        renderTopBar();
        boolean taskView = startPending || status.isTaskActive() || status.needsHelp()
                || status.pickupPending || status.awaitsElevator();
        pickLayout.setVisibility(taskView ? View.GONE : View.VISIBLE);
        taskLayout.setVisibility(taskView ? View.VISIBLE : View.GONE);
        if (taskView) renderTask();
        else renderPick();
        // Yardim beklenirken gorsel katman dugmeleri ortmesin.
        media.setHelpMode(status.needsHelp() || status.awaitsElevator());
    }

    /** Sunucu medyayi acmadiysa dugme gizlidir; ekran eskisi gibi gorunur. */
    private void renderMediaButton() {
        btnMedia.setVisibility(media.serverEnabled() ? View.VISIBLE : View.GONE);
        btnMedia.setText(media.muted() ? "♪ Ses ve görsel: kapalı (aç)" : "♪ Ses ve görsel: açık (kapat)");
    }

    private void renderTopBar() {
        tvConnection.setText(connected ? "● Bağlı" : "● Bağlantı yok");
        tvConnection.setTextColor(connected ? Texts.GREEN : Texts.RED);
        tvBattery.setText(status.batteryPercent >= 0
                ? "Batarya %" + Math.round(status.batteryPercent) : "Batarya —");
        tvMode.setText(connected ? Texts.modeText(status.modeCode, status.modeName) : "—");
        tvMode.setTextColor(connected ? Texts.modeColor(status.modeCode) : Texts.GREY);
        if (!connected) {
            showBanner(Texts.pick("banner.offline", "Sunucuya bağlanılamıyor"), Texts.RED);
        } else if (resultBanner != null) {
            showBanner(resultBanner, resultColor);
        } else {
            tvBanner.setVisibility(View.GONE);
        }
    }

    private void showBanner(String text, int color) {
        tvBanner.setText(text);
        tvBanner.setBackgroundColor(color);
        tvBanner.setVisibility(View.VISIBLE);
    }

    private void renderPick() {
        Waypoint selected = selectedWaypoint();
        tvSelected.setText("Hedef: " + (selected != null ? selected.name : "—"));
        String reason = Texts.startBlockReason(connected, status, selected != null);
        tvHint.setText(reason == null ? "" : reason);
        setEnabledLook(btnStart, reason == null);
        btnStart.setText(selected != null
                ? Texts.pick("btn.start", "ARACI GÖNDER:\n{target}", selected.name, "")
                : Texts.pick("btn.start_none", "ARACI GÖNDER\n(önce listeden hedef seçin)"));
    }

    private void renderTask() {
        // Teslim onayi: yalniz hedef ve onay dugmesi; onaylanmadan oda secimine donulmez.
        boolean pickup = status.pickupPending && !startPending && !status.isTaskActive() && !status.needsHelp();
        btnElevator.setVisibility(status.awaitsElevator() ? View.VISIBLE : View.GONE);
        btnElevator.setText(Texts.elevatorConfirmText(status.elevatorWaiting, status.elevatorTargetFloor));
        // Yardim modunda manager asansor onayini reddeder; once yardim onayi verilir.
        setEnabledLook(btnElevator, connected && !status.needsHelp());
        btnPickup.setVisibility(pickup ? View.VISIBLE : View.GONE);
        btnCancel.setVisibility(pickup ? View.GONE : View.VISIBLE);
        btnPickup.setText(Texts.pick("btn.pickup", "KARGOYU ALDIM\nYeni görev verebilirsiniz"));
        btnCancel.setText(Texts.pick("btn.cancel", "GÖREVİ İPTAL ET\nAraç bulunduğu yerde durur"));
        btnAck.setText(Texts.pick("btn.ack", "ARACI KONTROL ETTİM\nYeniden denemeye başlasın"));
        // Asansorde basilacak kat sunucudan gelir; asansor gorevi surerken ya da onay beklerken gorunur.
        String floorLine = Texts.floorLine(status.elevatorTargetFloor);
        boolean showFloor = !pickup && !floorLine.isEmpty()
                && (status.awaitsElevator() || status.modeCode == VehicleStatus.MODE_ELEVATOR);
        tvTaskFloor.setText(floorLine);
        tvTaskFloor.setVisibility(showFloor ? View.VISIBLE : View.GONE);
        if (pickup) {
            tvTaskTarget.setText("Hedef: " + (status.pickupName.isEmpty() ? "—" : status.pickupName));
            tvTaskState.setText(Texts.pick("pickup.help", "Varıldı. Kargoyu alıp onaylayın."));
            tvTaskState.setTextColor(Texts.GREEN);
            tvTaskMessage.setVisibility(View.GONE);
            tvTaskDistance.setVisibility(View.GONE);
            tvTaskPose.setVisibility(View.GONE);
            btnAck.setVisibility(View.GONE);
            setEnabledLook(btnPickup, connected);
            return;
        }
        String target = targetName();
        tvTaskTarget.setText("Hedef: " + (target == null || target.isEmpty() ? "—" : target));
        boolean waitingForState = startPending && !status.isTaskActive();
        if (status.awaitsElevator() && !status.needsHelp()) {
            tvTaskState.setText(Texts.elevatorHelpText(status.elevatorWaiting, status.elevatorTargetFloor));
            tvTaskState.setTextColor(Texts.ORANGE);
        } else {
            tvTaskState.setText(waitingForState ? "Başlatılıyor..." : Texts.taskText(status.taskCode, status.taskName));
            tvTaskState.setTextColor(Texts.modeColor(status.modeCode));
        }
        tvTaskMessage.setText(status.message);
        tvTaskMessage.setVisibility(status.message.isEmpty() ? View.GONE : View.VISIBLE);
        if (status.distanceRemaining >= 0) {
            tvTaskDistance.setText("Kalan mesafe: " + String.format(Locale.getDefault(), "%.1f m", status.distanceRemaining));
            tvTaskDistance.setVisibility(View.VISIBLE);
        } else {
            tvTaskDistance.setVisibility(View.GONE);
        }
        if (Double.isNaN(status.poseX)) {
            tvTaskPose.setVisibility(View.GONE);
        } else {
            tvTaskPose.setText(String.format(Locale.getDefault(), "Araç konumu: x=%.1f  y=%.1f", status.poseX, status.poseY));
            tvTaskPose.setVisibility(View.VISIBLE);
        }
        btnAck.setVisibility(status.needsHelp() ? View.VISIBLE : View.GONE);
        setEnabledLook(btnCancel, connected);
    }

    /** Gosterilecek hedef adi; gelistirici arayuzunden verilen adres de taninir. */
    private String targetName() {
        if (!startPending) {
            for (Waypoint w : goals) {
                if (status.isGoalAt(w.x, w.y)) return w.name;
            }
        }
        return activeTargetName != null ? activeTargetName : status.missionName;
    }

    private static void setEnabledLook(Button b, boolean enabled) {
        b.setEnabled(enabled);
        b.setAlpha(enabled ? 1f : 0.4f);
    }

    private void toast(String text) {
        Toast.makeText(this, text, Toast.LENGTH_LONG).show();
    }

    private void hideKeyboard() {
        InputMethodManager imm = (InputMethodManager) getSystemService(Context.INPUT_METHOD_SERVICE);
        if (imm != null) imm.hideSoftInputFromWindow(etSearch.getWindowToken(), 0);
    }

    private int dp(int value) {
        return Math.round(value * getResources().getDisplayMetrics().density);
    }

    /** Gorsel katmanin ortmemesi gereken bolgeler: ustte durum seridi, altta gorev dugmeleri. */
    private class ScreenAnchors implements MediaOverlay.Anchors {
        @Override
        public int topInset() {
            View lowest = tvBanner.isShown() ? tvBanner : btnMedia.isShown() ? btnMedia : topBar;
            Rect r = boundsInOverlay(lowest);
            return Math.max(0, r.bottom);
        }

        @Override
        public int bottomInset() {
            View first = !taskLayout.isShown() ? tvSelected : btnPickup.isShown() ? btnPickup
                    : btnAck.isShown() ? btnAck : btnElevator.isShown() ? btnElevator : btnCancel;
            if (!first.isShown()) return 0;
            return Math.max(0, mediaOverlay.getHeight() - boundsInOverlay(first).top);
        }

        @Override
        public Rect panelRect() {
            return taskLayout.isShown() ? boundsInOverlay(mediaPanel) : null;
        }

        private Rect boundsInOverlay(View view) {
            int[] at = new int[2];
            int[] origin = new int[2];
            view.getLocationInWindow(at);
            mediaOverlay.getLocationInWindow(origin);
            int left = at[0] - origin[0];
            int top = at[1] - origin[1];
            return new Rect(left, top, left + view.getWidth(), top + view.getHeight());
        }
    }

    /** Oda listesi satirlari; secili satir acik mavi gosterilir. */
    private class WaypointAdapter extends BaseAdapter {
        @Override
        public int getCount() {
            return shown.size();
        }

        @Override
        public Object getItem(int position) {
            return shown.get(position);
        }

        @Override
        public long getItemId(int position) {
            return position;
        }

        @Override
        public View getView(int position, View convertView, ViewGroup parent) {
            TextView tv = convertView instanceof TextView
                    ? (TextView) convertView : new TextView(MainActivity.this);
            tv.setPadding(dp(16), dp(16), dp(16), dp(16));
            tv.setTextSize(22);
            tv.setTextColor(0xFF212121);
            Waypoint w = shown.get(position);
            tv.setText(w.name);
            tv.setBackgroundColor(w.id.equals(selectedId) ? 0xFFBBDEFB : 0x00000000);
            return tv;
        }
    }
}
