package com.example.agv_tablet_ui;

import org.json.JSONObject;

import java.util.HashMap;
import java.util.Iterator;
import java.util.Map;

/**
 * Sunucu kodlarini kargocuya gosterilecek Turkce metne ve renge ceviren tablolar.
 * Her metnin yerlesik bir hali vardir; sunucu GET /ui/texts ile ayni anahtarli metin gonderirse o
 * kullanilir (APK guncellemeden degisir). Metinlerde {floor} (asansor hedef kati) ve {target}
 * (secili hedef adi) yer tutucu olabilir; deger bossa o sunucu metni yerine yerlesik metin gelir.
 *
 * Anahtarlar: mode.&lt;MOD&gt;, task.&lt;GOREV&gt;, btn.start, btn.start_none, btn.cancel, btn.ack,
 * btn.pickup, btn.start_multi, btn.clear, pickup.help, elevator.confirm.&lt;adim&gt;,
 * elevator.help.&lt;adim&gt;, elevator.floor, elevator.retry, elevator.unavailable, mission.stop,
 * mission.phase.&lt;evre&gt;, mission.map_switching, result.succeeded, result.canceled, result.failed,
 * banner.offline, error.&lt;kod&gt;.
 */
public final class Texts {
    public static final int GREEN = 0xFF2E7D32;
    public static final int BLUE = 0xFF1565C0;
    public static final int ORANGE = 0xFFEF6C00;
    public static final int RED = 0xFFC62828;
    public static final int GREY = 0xFF616161;

    private static volatile Map<String, String> overrides = new HashMap<>();

    private Texts() {
    }

    /** Sunucudan gelen metinleri uygular; null ya da bos gelirse yerlesik metinlere donulur. */
    public static void setOverrides(JSONObject texts) {
        Map<String, String> next = new HashMap<>();
        if (texts != null) {
            Iterator<String> keys = texts.keys();
            while (keys.hasNext()) {
                String key = keys.next();
                String value = texts.optString(key, "");
                if (!value.isEmpty()) next.put(key, value);
            }
        }
        overrides = next;
    }

    /** Sunucu metni kullanilabiliyorsa onu, yoksa yerlesik metni dondurur; yer tutucular doldurulur. */
    public static String pick(String key, String builtin, String target, String floor) {
        String text = overrides.get(key);
        boolean usable = text != null
                && !(floor.isEmpty() && text.contains("{floor}"))
                && !(target.isEmpty() && text.contains("{target}"));
        return (usable ? text : builtin).replace("{floor}", floor).replace("{target}", target);
    }

    public static String pick(String key, String builtin) {
        return pick(key, builtin, "", "");
    }

    /** Arac modunun okunur adi; bilinmeyen modda sunucunun verdigi ad gosterilir. */
    public static String modeText(int code, String name) {
        String builtin;
        switch (code) {
            case VehicleStatus.MODE_BOOT: builtin = "Araç başlıyor"; break;
            case VehicleStatus.MODE_IDLE: builtin = "Hazır"; break;
            case VehicleStatus.MODE_MANUAL: builtin = "Elle sürüş"; break;
            case VehicleStatus.MODE_NAVIGATING: builtin = "Görevde"; break;
            case VehicleStatus.MODE_RECOVERING: builtin = "Engelden kurtuluyor"; break;
            case VehicleStatus.MODE_HELP: builtin = "Yardım gerekli"; break;
            case VehicleStatus.MODE_FAULT: builtin = "Arıza"; break;
            case VehicleStatus.MODE_ELEVATOR: builtin = "Asansörde"; break;
            default: builtin = name.isEmpty() ? "Bilinmiyor" : name; break;
        }
        return pick("mode." + name, builtin);
    }

    /** Arac modunun rengi. */
    public static int modeColor(int code) {
        switch (code) {
            case VehicleStatus.MODE_IDLE: return GREEN;
            case VehicleStatus.MODE_NAVIGATING:
            case VehicleStatus.MODE_ELEVATOR: return BLUE;
            case VehicleStatus.MODE_MANUAL:
            case VehicleStatus.MODE_RECOVERING: return ORANGE;
            case VehicleStatus.MODE_HELP:
            case VehicleStatus.MODE_FAULT: return RED;
            default: return GREY;
        }
    }

    /** Gorev durumunun okunur adi; bilinmeyen durumda sunucunun verdigi ad gosterilir. */
    public static String taskText(int code, String name) {
        String builtin;
        switch (code) {
            case 0: builtin = "Görev yok"; break;
            case 1: builtin = "Rota planlanıyor"; break;
            case 2: builtin = "Hedefe gidiyor"; break;
            case 3: builtin = "Engel var, bekliyor"; break;
            case 4: builtin = "Yeniden deniyor"; break;
            case 5: builtin = "Takıldı"; break;
            case 6: builtin = "Kurtarma manövrası"; break;
            case 7: builtin = "Hedefe hizalanıyor"; break;
            case 8: builtin = "Tamamlandı"; break;
            case 9: builtin = "Başarısız"; break;
            case 10: builtin = "Duraklatıldı (kol devrede)"; break;
            case 11: builtin = "Konum yeniden bulunuyor"; break;
            case 12: builtin = "Geçitten geçiyor"; break;
            case 13: builtin = "Asansör görevi sürüyor"; break;
            case 14: builtin = "Asansör onayı bekliyor"; break;
            default: builtin = name.isEmpty() ? "Bilinmiyor" : name; break;
        }
        return pick("task." + name, builtin);
    }

    /** Hedef action sonucunu (SUCCEEDED, CANCELED, ABORTED) kargocuya anlatir. */
    public static String resultText(String status, boolean userCancelled) {
        if ("SUCCEEDED".equals(status)) return pick("result.succeeded", "Hedefe varıldı");
        if ("CANCELED".equals(status) || userCancelled) {
            return pick("result.canceled", "Görev iptal edildi");
        }
        return pick("result.failed", "Görev başarısız oldu");
    }

    /**
     * Asansor onay dugmesinin yazisi; ilk satir ne olacagini, ikinci satir sonucunu soyler.
     * Gelistirici arayuzundeki "Kapi acik, gir" / "Kata gelindi, cik" onaylariyla ayni islemdir.
     */
    public static String elevatorConfirmText(String waitingFor, String floor) {
        String builtin;
        switch (waitingFor) {
            case "door_open":
                builtin = "ASANSÖR KAPISI AÇIK\nAraç asansöre binsin";
                break;
            case "floor_ready":
                builtin = floor.isEmpty()
                        ? "HEDEF KATA GELİNDİ, KAPI AÇIK\nAraç asansörden çıksın"
                        : "{floor}. KATA GELİNDİ, KAPI AÇIK\nAraç asansörden çıksın";
                break;
            default:
                builtin = "ASANSÖR ADIMINI ONAYLA\nAraç devam etsin";
                break;
        }
        return pick("elevator.confirm." + waitingFor, builtin, "", floor);
    }

    /** Asansorde kullanicidan istenen yardimin anlatimi. */
    public static String elevatorHelpText(String waitingFor, String floor) {
        String builtin;
        switch (waitingFor) {
            case "door_timeout":
                builtin = "Asansör kapısı açılmadı.\nTekrar deneyin ya da başka asansörü deneyin.";
                break;
            case "door_open":
                builtin = "Lütfen asansörü çağırın.\nAsansör kapısı açılınca haber verin.";
                break;
            case "floor_ready":
                builtin = floor.isEmpty()
                        ? "Lütfen hedef kata basın.\nKata gelinip kapı açılınca haber verin."
                        : "Lütfen {floor}. kata basın.\nKata gelinip kapı açılınca haber verin.";
                break;
            default:
                builtin = "Asansörde yardımınız gerekiyor.";
                break;
        }
        return pick("elevator.help." + waitingFor, builtin, "", floor);
    }

    /** Asansorde basilacak kati bildiren satir; kat bilinmiyorsa bos. */
    public static String floorLine(String floor) {
        if (floor.isEmpty()) return "";
        return pick("elevator.floor", "Asansörde basılacak kat: {floor}", "", floor);
    }

    /** Asansor kapisi beklerken "tekrar dene" dugmesinin yazisi. */
    public static String elevatorRetryText() {
        return pick("elevator.retry", "TEKRAR DENE\nKapı beklemesi baştan başlar");
    }

    /** "Bu asansor kullanilamiyor" dugmesinin yazisi. */
    public static String elevatorUnavailableText() {
        return pick("elevator.unavailable", "BU ASANSÖR KULLANILAMIYOR\nBaşka asansör denensin");
    }

    /** Katin okunur adi; bulunulan kat isaretlenir. */
    public static String floorName(String floor, boolean current) {
        if (floor.isEmpty()) return "";
        return "Kat " + floor + (current ? " · buradasınız" : "");
    }

    /** Gorev satiri: "Durak 2/3: Oda 401 (Kat 2)". */
    public static String stopLine(int index, int total, String name, String floor) {
        String where = floor.isEmpty() ? "" : " (Kat " + floor + ")";
        return pick("mission.stop", "Durak {n}/{total}: {name}{where}")
                .replace("{n}", String.valueOf(index + 1)).replace("{total}", String.valueOf(total))
                .replace("{name}", name).replace("{where}", where);
    }

    /** Manager gorev evresinin kargocuya gorunen metni. */
    public static String phaseText(String phase) {
        String builtin;
        switch (phase) {
            case VehicleStatus.PHASE_WAITING: builtin = "Varıldı, kargo teslimi bekleniyor"; break;
            case VehicleStatus.PHASE_RETURNING: builtin = "Terminale dönüyor"; break;
            default: builtin = "Durağa gidiyor"; break;
        }
        return pick("mission.phase." + phase, builtin);
    }

    /** Harita degisirken gosterilen uyari. */
    public static String mapSwitchingText() {
        return pick("mission.map_switching", "Harita değişiyor, araç kısa süre bekliyor");
    }

    /** Sunucu hata kodunu Turkce mesaja cevirir; bilinmeyen kodda sunucu mesajini kullanir. */
    public static String errorText(String code, String serverMessage) {
        if (code == null) return serverMessage;
        String custom = overrides.get("error." + code);
        if (custom != null) return custom;
        switch (code) {
            case "network": return "Sunucuya ulaşılamıyor";
            case "pickup_pending": return "Önce kargonun alındığını onaylayın";
            case "not_idle": return "Araç şu an hazır değil";
            case "waypoint_not_found": return "Hedef noktası bulunamadı";
            case "not_a_goal": return "Bu nokta hedef olarak seçilemez";
            case "ros_unavailable": return "Araç sistemi (ROS) bağlı değil";
            case "no_state": return "Araç durumu henüz alınamadı";
            case "goal_rejected": return "Araç hedefi kabul etmedi";
            case "no_addresses": return "Adres listesi henüz alınamadı";
            case "manager_unavailable": return "Araç yönetim yazılımı çalışmıyor";
            case "manager_timeout": return "Araç yönetim yazılımı cevap vermedi";
            case "elevator_changed": return "Asansör adımı değişti, ekrana tekrar bakın";
            case "map_switching": return "Harita değişiyor, biraz bekleyip tekrar deneyin";
            case "mission_active": return "Araç zaten bir görevde";
            case "pickup_rejected": return "Teslim onayı kabul edilmedi: " + serverMessage;
            case "elevator_switch_rejected": return "Başka asansör bulunamadı: " + serverMessage;
            case "elevator_rejected": return "Asansör onayı kabul edilmedi: " + serverMessage;
            default: return serverMessage;
        }
    }

    /**
     * Görevi başlatmanın engellenme nedeni; engel yoksa null.
     * Sunucunun IDLE dışında 409 verme kuralıyla aynıdır.
     */
    public static String startBlockReason(boolean connected, VehicleStatus s, boolean hasSelection) {
        if (!connected) return "Sunucuya bağlı değil";
        if (!s.rosConnected) return "Araç sistemi (ROS) bağlı değil";
        if (s.mapSwitching) return mapSwitchingText();
        if (s.modeCode != VehicleStatus.MODE_IDLE) {
            return "Araç henüz hazır değil: " + modeText(s.modeCode, s.modeName);
        }
        if (!hasSelection) return "Listeden en az bir oda seçin";
        return null;
    }
}
