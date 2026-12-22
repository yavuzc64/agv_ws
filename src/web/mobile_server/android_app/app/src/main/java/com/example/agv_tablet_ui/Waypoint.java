package com.example.agv_tablet_ui;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/** Sunucudan gelen isimli hedef noktasi; arama ve siralama yardimcilarini da tasir. */
public class Waypoint {
    public final String id;
    public final String name;
    public final String type;
    public final double x;
    public final double y;
    public final double yaw;
    /** Kat metni ("-1", "2"); eski sunucuda bos. */
    public final String floor;
    /** Etkin (robotun bulundugu) katin noktasi mi. */
    public final boolean current;

    public Waypoint(String id, String name, String type, double x, double y, double yaw,
                    String floor, boolean current) {
        this.id = id;
        this.name = name;
        this.type = type;
        this.x = x;
        this.y = y;
        this.yaw = yaw;
        this.floor = floor;
        this.current = current;
    }

    /** Hedef olarak secilebilir mi (type == "goal"). */
    public boolean isGoal() {
        return "goal".equals(type);
    }

    /** GET /waypoints cevabindaki "waypoints" dizisini listeye cevirir. */
    public static List<Waypoint> listFromJson(JSONObject root) throws JSONException {
        List<Waypoint> out = new ArrayList<>();
        JSONArray arr = root.getJSONArray("waypoints");
        for (int i = 0; i < arr.length(); i++) {
            JSONObject o = arr.getJSONObject(i);
            out.add(new Waypoint(
                    o.getString("id"),
                    o.optString("name", o.getString("id")),
                    o.optString("type", "goal"),
                    o.optDouble("x", 0),
                    o.optDouble("y", 0),
                    o.optDouble("yaw", 0),
                    o.optString("floor", ""),
                    o.optBoolean("current", false)));
        }
        return out;
    }

    /** Yalniz hedef (goal) noktalarini doner. */
    public static List<Waypoint> onlyGoals(List<Waypoint> all) {
        List<Waypoint> out = new ArrayList<>();
        for (Waypoint w : all) {
            if (w.isGoal()) out.add(w);
        }
        return out;
    }

    /** Arama icin metni sadelestirir: kucuk harf, Turkce harfler ASCII'ye. */
    public static String fold(String s) {
        StringBuilder sb = new StringBuilder(s.length());
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case 'İ': case 'I': case 'ı': c = 'i'; break;
                case 'Ş': case 'ş': c = 's'; break;
                case 'Ğ': case 'ğ': c = 'g'; break;
                case 'Ü': case 'ü': c = 'u'; break;
                case 'Ö': case 'ö': c = 'o'; break;
                case 'Ç': case 'ç': c = 'c'; break;
                default: break;
            }
            sb.append(Character.toLowerCase(c));
        }
        return sb.toString().toLowerCase(Locale.ROOT);
    }

    /** Ismi aranan metni iceren noktalari (sirayi koruyarak) doner; bos arama hepsini verir. */
    public static List<Waypoint> filter(List<Waypoint> all, String query) {
        String q = fold(query == null ? "" : query.trim());
        if (q.isEmpty()) return new ArrayList<>(all);
        List<Waypoint> out = new ArrayList<>();
        for (Waypoint w : all) {
            if (fold(w.name).contains(q)) out.add(w);
        }
        return out;
    }

    /** Siralama: once kat (artan), kat icinde dogal sira: "Oda 2" < "Oda 10". */
    public static void sortNatural(List<Waypoint> list) {
        Collections.sort(list, new Comparator<Waypoint>() {
            @Override
            public int compare(Waypoint a, Waypoint b) {
                int c = compareFloors(a.floor, b.floor);
                return c != 0 ? c : naturalCompare(fold(a.name), fold(b.name));
            }
        });
    }

    /** Kat metinlerini sayiya gore karsilastirir; sayi olmayan kat sona gider. */
    static int compareFloors(String a, String b) {
        double x = floorNumber(a);
        double y = floorNumber(b);
        if (x != y) return x < y ? -1 : 1;
        return a.compareTo(b);
    }

    private static double floorNumber(String floor) {
        try {
            return Double.parseDouble(floor);
        } catch (NumberFormatException e) {
            return Double.MAX_VALUE;
        }
    }

    static int naturalCompare(String a, String b) {
        int i = 0;
        int j = 0;
        while (i < a.length() && j < b.length()) {
            if (Character.isDigit(a.charAt(i)) && Character.isDigit(b.charAt(j))) {
                int si = i;
                int sj = j;
                while (i < a.length() && Character.isDigit(a.charAt(i))) i++;
                while (j < b.length() && Character.isDigit(b.charAt(j))) j++;
                String na = a.substring(si, i).replaceFirst("^0+(?=.)", "");
                String nb = b.substring(sj, j).replaceFirst("^0+(?=.)", "");
                if (na.length() != nb.length()) return na.length() - nb.length();
                int c = na.compareTo(nb);
                if (c != 0) return c;
            } else {
                int c = Character.compare(a.charAt(i), b.charAt(j));
                if (c != 0) return c;
                i++;
                j++;
            }
        }
        return (a.length() - i) - (b.length() - j);
    }
}
