package com.example.agv_tablet_ui;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;

/** Sunucudan gelen arac durumunun tablet tarafindaki anlik kopyasi. */
public class VehicleStatus {
    public static final int MODE_BOOT = 0;
    public static final int MODE_IDLE = 1;
    public static final int MODE_MANUAL = 2;
    public static final int MODE_NAVIGATING = 3;
    public static final int MODE_RECOVERING = 4;
    public static final int MODE_HELP = 5;
    public static final int MODE_FAULT = 6;
    public static final int MODE_ELEVATOR = 7;

    public static final int TASK_NONE = 0;
    public static final int TASK_DONE = 8;
    public static final int TASK_FAILED = 9;
    /** Suren hedefin adres sayilmasi icin en buyuk sapma [m]. */
    private static final double GOAL_TOLERANCE_M = 0.01;

    public boolean rosConnected = false;
    public int modeCode = -1;
    public int taskCode = TASK_NONE;
    public String message = "";
    /** Sunucunun verdigi mod ve gorev durumu adlari (BOOT, IDLE, ... FOLLOW, ELEVATOR_WAIT). */
    public String modeName = "";
    public String taskName = "";
    /** Asansorde basilacak kat (sunucudan; ornegin "3"); bilinmiyorsa bos. */
    public String elevatorTargetFloor = "";
    /** Manager'in suren hedefi (harita cercevesi); bilinmiyorsa NaN. */
    public double goalX = Double.NaN;
    public double goalY = Double.NaN;
    public double poseX = Double.NaN;
    public double poseY = Double.NaN;
    public double poseYaw = Double.NaN;
    /** Yuzde 0-100; bilinmiyorsa negatif. */
    public double batteryPercent = -1;
    public double batteryVoltage = Double.NaN;
    /** Hedefe kalan mesafe [m]; bilinmiyorsa negatif. */
    public double distanceRemaining = -1;
    /** Asansor gorevinin bekledigi onay (door_open, floor_ready; baska deger de olabilir); yoksa bos. */
    public String elevatorWaiting = "";
    /**
     * Kullanici "asansor kapisi acik" onayini verdi; kapi kontrolu sonucu kapi yine beklenirse
     * (door_open tekrar) kapi acilmadi demektir ve yalniz "tekrar dene" / "baska asansor" kalir.
     */
    public boolean doorConfirmed = false;
    /** ElevatorRide.STAGE_*: 1 = kabine giris. Giris durup onay (resume) beklerken kapi acilmamistir. */
    public int elevatorStage = 0;
    private static final int STAGE_ENTER_CABIN = 1;
    private static final int STAGE_EXIT_CABIN = 2;
    /** Asansor alternatifi var mi (bilgi; "kullanilamiyor" dugmesini manager kendisi reddeder). */
    public boolean elevatorHasAlternatives = false;
    /** Sunucunun bildirdigi suren duragin adi; gorev yoksa bos. */
    public String missionName = "";

    /** Manager gorev evreleri: idle, driving, waiting_confirm, returning. */
    public static final String PHASE_IDLE = "idle";
    public static final String PHASE_DRIVING = "driving";
    public static final String PHASE_WAITING = "waiting_confirm";
    public static final String PHASE_RETURNING = "returning";

    /** Teslimat gorevi; manager'in verdigi durak sirasiyla (secim sirasi degil). */
    public String missionPhase = PHASE_IDLE;
    public int missionIndex = 0;
    public String missionMessage = "";
    public final List<String> stopNames = new ArrayList<>();
    public final List<String> stopFloors = new ArrayList<>();
    /** Manager harita degistiriyor (hedef kabul etmez). */
    public boolean mapSwitching = false;

    /** Varildi, "kargo alindi" onayi bekleniyor. */
    public boolean pickupPending = false;
    /** Onay beklenen hedefin adi. */
    public String pickupName = "";

    /** GET /status cevabi veya "snapshot" olayi ile tum alanlari gunceller. */
    public void applySnapshot(JSONObject o) {
        rosConnected = o.optBoolean("ros_connected", false);
        applyMission(o.optJSONObject("mission"));
        JSONObject state = o.optJSONObject("state");
        if (state != null) applyState(state);
        JSONObject pose = o.optJSONObject("pose");
        if (pose != null) applyPose(pose);
        JSONObject battery = o.optJSONObject("battery");
        if (battery != null) applyBattery(battery);
        applyPickup(o.optJSONObject("pickup"));
    }

    /** Tek bir olayi (state, pose, battery, mission_feedback) isimine gore uygular. */
    public void applyEvent(String name, JSONObject data) {
        if ("snapshot".equals(name)) applySnapshot(data);
        else if ("state".equals(name)) applyState(data);
        else if ("pose".equals(name)) applyPose(data);
        else if ("battery".equals(name)) applyBattery(data);
        else if ("pickup".equals(name)) applyPickup(data);
        else if ("mission".equals(name)) applyMission(data);
        else if ("mission_feedback".equals(name)) {
            distanceRemaining = data.optDouble("distance_remaining", -1);
        }
    }

    /** Sunucunun gorev gorunumu: {phase, active, index, total, message, stops:[{id,name,floor}]}. */
    private void applyMission(JSONObject m) {
        stopNames.clear();
        stopFloors.clear();
        if (m == null || !m.optBoolean("active", false)) {
            missionPhase = PHASE_IDLE;
            missionIndex = 0;
            missionMessage = m == null ? "" : m.optString("message", "");
            missionName = "";
            return;
        }
        missionPhase = m.optString("phase", PHASE_IDLE);
        missionIndex = m.optInt("index", 0);
        missionMessage = m.optString("message", "");
        JSONArray stops = m.optJSONArray("stops");
        for (int i = 0; stops != null && i < stops.length(); i++) {
            JSONObject stop = stops.optJSONObject(i);
            if (stop == null) continue;
            stopNames.add(stop.optString("name", ""));
            stopFloors.add(stop.optString("floor", ""));
        }
        missionName = PHASE_RETURNING.equals(missionPhase) || missionIndex >= stopNames.size()
                ? "" : stopNames.get(missionIndex);
    }

    /** Teslimat gorevi suruyor mu (durak, onay bekleme ya da terminale donus). */
    public boolean isMissionActive() {
        return !PHASE_IDLE.equals(missionPhase);
    }

    /** Eski sunucu bu alani yollamaz; o durumda onay beklenmez. */
    private void applyPickup(JSONObject p) {
        pickupPending = p != null && p.optBoolean("pending", false);
        pickupName = pickupPending ? p.optString("name", "") : "";
    }

    private void applyState(JSONObject s) {
        modeCode = s.optInt("mode_code", -1);
        taskCode = s.optInt("task_state_code", TASK_NONE);
        message = s.optString("message", "");
        modeName = s.optString("mode", "");
        taskName = s.optString("task_state", "");
        elevatorTargetFloor = s.optString("elevator_target_floor", "");
        elevatorWaiting = s.optString("elevator_waiting_for", "");
        elevatorStage = s.optInt("elevator_stage", 0);
        JSONArray alt = s.optJSONArray("elevator_alternatives");
        elevatorHasAlternatives = alt != null && alt.length() > 0;
        mapSwitching = message.contains("harita degisiyor");
        // Onay kapi icindi; kapi kontrolu surerken (mod ELEVATOR, onay beklenmez) isaret korunur.
        if (!"door_open".equals(elevatorWaiting) && (!elevatorWaiting.isEmpty() || modeCode != MODE_ELEVATOR)) {
            doorConfirmed = false;
        }
        JSONObject goal = s.optJSONObject("goal");
        goalX = goal != null ? goal.optDouble("x", Double.NaN) : Double.NaN;
        goalY = goal != null ? goal.optDouble("y", Double.NaN) : Double.NaN;
    }

    private void applyPose(JSONObject p) {
        poseX = p.optDouble("x", Double.NaN);
        poseY = p.optDouble("y", Double.NaN);
        poseYaw = p.optDouble("yaw", Double.NaN);
    }

    private void applyBattery(JSONObject b) {
        batteryPercent = b.isNull("percentage") ? -1 : b.optDouble("percentage", -1);
        batteryVoltage = b.optDouble("voltage", Double.NaN);
    }

    /** Arac gorev yurutuyor ya da gorevi askida mi (bitmis/yok degil). */
    public boolean isTaskActive() {
        if (isMissionActive()) return true;
        if (modeCode == MODE_NAVIGATING || modeCode == MODE_RECOVERING) return true;
        return taskCode != TASK_NONE && taskCode != TASK_DONE && taskCode != TASK_FAILED;
    }

    /** Yardim onayi gerektiren modda mi. */
    public boolean needsHelp() {
        return modeCode == MODE_HELP || modeCode == MODE_FAULT;
    }

    /** Kapi onayi verildi ama kapi acilmadi: kapi yeniden bekleniyor. */
    public boolean doorTimedOut() {
        return (doorConfirmed && "door_open".equals(elevatorWaiting)) || isCabinEntryStalled();
    }

    /** Kabine giris durdu ve devam onayi bekleniyor (manager: kapi kapali ya da yol tikali). */
    public boolean isCabinEntryStalled() {
        return "resume".equals(elevatorWaiting) && elevatorStage == STAGE_ENTER_CABIN;
    }

    /** Kabinden cikis durdu: robot kabin icinde, onayla kabin noktasindan yeniden denenir. */
    public boolean isCabinExitStalled() {
        return "resume".equals(elevatorWaiting) && elevatorStage == STAGE_EXIT_CABIN;
    }

    /** Asansor gorevi operator onayi bekliyor mu. */
    public boolean awaitsElevator() {
        return !elevatorWaiting.isEmpty();
    }

    /** Suren hedef bu nokta mi. */
    public boolean isGoalAt(double x, double y) {
        return Math.hypot(goalX - x, goalY - y) <= GOAL_TOLERANCE_M;
    }

    /** Yeni bir gorev baslarken kalan mesafeyi sifirlar. */
    public void resetDistance() {
        distanceRemaining = -1;
    }
}
