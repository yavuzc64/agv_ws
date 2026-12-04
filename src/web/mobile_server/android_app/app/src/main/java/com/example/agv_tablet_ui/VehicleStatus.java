package com.example.agv_tablet_ui;

import org.json.JSONObject;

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
    /** Sunucunun bildirdigi suren gorev hedefi adi; yoksa bos. */
    public String missionName = "";

    /** Varildi, "kargo alindi" onayi bekleniyor. */
    public boolean pickupPending = false;
    /** Onay beklenen hedefin adi. */
    public String pickupName = "";

    /** GET /status cevabi veya "snapshot" olayi ile tum alanlari gunceller. */
    public void applySnapshot(JSONObject o) {
        rosConnected = o.optBoolean("ros_connected", false);
        JSONObject mission = o.optJSONObject("mission");
        boolean running = mission != null && !mission.optBoolean("finished", false);
        missionName = running ? mission.optString("name", "") : "";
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
        else if ("mission_feedback".equals(name)) {
            distanceRemaining = data.optDouble("distance_remaining", -1);
        }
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
        if (modeCode == MODE_NAVIGATING || modeCode == MODE_RECOVERING) return true;
        return taskCode != TASK_NONE && taskCode != TASK_DONE && taskCode != TASK_FAILED;
    }

    /** Yardim onayi gerektiren modda mi. */
    public boolean needsHelp() {
        return modeCode == MODE_HELP || modeCode == MODE_FAULT;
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
