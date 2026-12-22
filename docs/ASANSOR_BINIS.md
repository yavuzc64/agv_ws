# Asansöre biniş: testler, sonuçlar ve kararlar

**BLUF:** Robot komutsuz olarak oda kapısına gider, kapıdan lidarla ortalayarak geçer ve asansör önüne varır (sahada doğrulandı, K26). Ön odadan çıkış için `exit_room` ve `round_trip` senaryoları yazıldı. Çıkışın ilk sürümü iki kez başarısız oldu, düzeltmeler yapıldı, düzeltilmiş tam tur henüz sahada denenmedi. Kabin girişi (40 cm'de durma) kodlu ama hiç denenmedi.

**Yeni yol (K27, 2026-12-02):** asansör artık manager'a bağlı. Konsolda "Asansör paneli" → asansör seç → "Asansöre git"; kapı açık ve kata gelindi onaylarını panel verir. Nav2 yalnız `door_out`'a kadar sürer, devirden sonra yürütücü (`/agv_elevator/ride`) sürer. Noktalar harita editöründen (`docs`: `src/web/map_editor/docs/KULLANIM_NOKTALAR.md` "Asansör noktaları"), yayınlanan pakette `elevators.yaml` olur. Aşağıdaki `elevator_scenario` yolu F7 saha denemesi geçene kadar kalır, sonra `archive/`'e taşınır. Robotsuz testler: `scripts/elevator_integration_test.py` ve `scripts/elevator_executor_smoke.py` (ROS_DOMAIN_ID=96). Gerçek robotta henüz denenmedi.

Kayıtlar: `test_logs/autonomy/elevator_*.log` ve `autonomy_*.log`. Karar özeti: `docs/DECISION_LOG.md` K26. Tarih: 2026-12-02, branch `Asansor`.

## 1. Senaryolar ve çalıştırma

Kod: `src/navigation/agv_manager/agv_manager/nodes/elevator_scenario.py`, ayar: `config/elevator_scenario.yaml`, kontrol betiği: `scripts/autonomy_ctl.sh` (tmux, SSH kopsa da sürer). Her senaryo MOTOR SÜRER; robotu izleyen biri ve e-stop elde olmalı.

| Senaryo | Komut | Akış |
|---|---|---|
| `board` (varsayılan) | `autonomy_ctl.sh elevator-start` | NAV_ROOM → PASS_ROOM_DOOR → NAV_ELEVATOR → ENTER_ELEVATOR (önde 40 cm kalınca dur) |
| `exit_room` | `autonomy_ctl.sh exit-start` | Robot elle odaya konur; GatePass robotun yerinden kapının 1 m dışına |
| `round_trip` | `autonomy_ctl.sh roundtrip-start` | NAV_ROOM → PASS_ROOM_DOOR → GO_ELEVATOR → PIVOT_OUT → EXIT_MID → eksen kontrolü → PASS_OUT |

Önce otonomi çalışıyor (`autonomy_ctl.sh start`) ve manager IDLE olmalı. Eski senaryo oturumu açıksa önce `elevator-stop`.

## 2. Kapıdan geçiş algoritması (GatePass)

GatePass `agv_recovery` içinde (`gate_pass.cpp`). Kapıda Nav2 kullanılmaz:

- **Hat:** A'dan B'ye düz çizgi, pivot yok.
- **Ortalama:** Lidar sol ve sağ mesafe farkından `(sol − sağ)/2` yanal düzeltme üretir; yol hattından sapmayla harmanlanır. Lidar ağırlığı 0'dan başlayıp `gate_blend_time` (0,4 sn) içinde yükselir.
- **İptal koşulları:** yanal hata > 0,25 m (`gate_abort_shift`, "ortalama hatası çok büyük"), yön hatası > 0,6 rad (`gate_abort_heading`), ilerleme yok, 150 sn zaman aşımı.
- **Dönüş sınırı:** `gate_max_curvature` 0,25 1/m. 10 cm yanal hatayı gidermek yaklaşık 1,5 m yol ister.
- **Monitörü atlama:** Komutlar `/cmd_vel_gate` (twist_mux öncelik 20) ile gider; hız tavanı 0,20 m/s ve 0,30 rad/s. Kol komutu yine önce gelir.

Pivot (yerinde dönme) GatePass'te yok. Çıkış için ayrı PIVOT_OUT adımı yazıldı: TF'ten yaw okunur, 0,1–0,3 rad/s ile dönülür, 0,08 rad toleransla durulur, 40 sn zaman aşımı.

## 3. Testler ve sonuçlar

| # | Deneme | Sonuç | Sebep ve çözüm |
|---|---|---|---|
| 1 | Kapıya girişte robot duruyor | Başarısız | GatePass hızı 0,045 m/s'ye indiriyordu; monitör 0,05 m/s altını "yerinde dönüş" sayıp çıkışı sıfırladı. `gate_min_speed_fraction` 0,5, hız 0,12 m/s. |
| 2 | Kapıya yaklaşırken duruyor | Başarısız | Monitör dönen GatePass'i sabit yay sanıp sağ kasaya çarpacak görüyordu. `gate_max_curvature`, `gate_slow_shift` 0,03, kapıya 1,0 m koşu yolu (`room_door_back_m`). |
| 3 | Kapı kasası monitör payında | Başarısız | Marjlar gevşetmek yetmedi. **Kullanıcı kararı:** monitör ve PLC çalışmasa da olur; geçit adımlarında monitör atlanır. |
| 4 | Kapının en dar kısmını geçti, sonra takıldı | Kısmi | Planlayıcı kasaya değen footprint yüzünden plan bulamıyordu. Bitiş 1,2/1,8 m yerine 1,5 m. Takılırsa yavaş geri çekilip yeniden deneme (3 kez). |
| 5 | Kapıdan geçip asansör önüne vardı | **Başarılı (K26)** | Log `elevator_..._160032`: DONE. Kabin girişi ve çıkış yapılmadı. |
| 6 | `exit_room`, çıkış | Başarısız | GatePass başladıktan 14 ms sonra "ortalama hatası çok büyük" (`elevator_..._160741`). |
| 7 | `round_trip`, ilk sürüm | Başarısız, e-stop | Ters yön çıkışı duvara gidiyordu (`elevator_..._163501`). |
| 8 | Düzeltilmiş `round_trip` | **Denenmedi** | Sıradaki saha testi. |

**Deneme 6, sebep:** Hattın başı navigasyon hedefiydi, robotun gerçek konumu değildi. Hedef toleransı 0,15 m; robot sapınca ilk adımda yanal sapma 0,25 m'yi aştı. Robotun gerçek konumu kayıtlı olmadığı için kesin doğrulanamadı. Çözüm: hat robotun TF konumundan başlar.

**Deneme 7, sebep:** Hattı robotun konumundan başlatmak, robot eksenin yaklaşık 31 cm yanındayken hattı kapı merkezine eğik yaptı. Kapı kasasında hâlâ yaklaşık 15 cm sapma kaldı; pay robotun her yanında yaklaşık 5 cm (aralık 0,75 m, robot 0,65 m). Lidar düzeltmesi dönüş sınırı yüzünden yetişemez. "İlerleme yok" hatası ve UnderVoltage e-stop'un sonucuydu. Çözüm: çıkış girişin tersi yapıldı (bkz. kararlar).

Teşhis için robot konumunu loglamak şarttır: `cikis hatti basi`, `cikis ara hatti`, `kapi eksenine oturuldu, yanal sapma` satırları bunu verir.

## 4. Kararlar

1. **Kapıda GatePass kullanılır, navigasyon kullanılmaz.** Haritada geçit bölgesi yok, ön oda dar ve collision monitör Nav2'yi sürekli durduruyordu. Senaryo düğümü GatePass'i doğrudan `/agv_recovery/recover` ile ister.
2. **Monitör ve PLC kapıda devre dışı kabul edildi (kullanıcı, 2026-12-02).** Gövde 60x60 sayılır, sürtme riski kabul edilir, yalnızca lidarla ortalanır.
3. **PLC alan modu geçit adımlarında pivot** (kullanıcı, 2026-12-02): senaryo `/plc/field_mode` konusuna saniyede bir `pivot` yazar (PLC 5 sn sonra normale döner), adım bitince `normal`. PLC güvenlik alanı bu modda kapalıdır. Kapatmak için `plc_pivot_enabled: 0.0`.
4. **Hız yavaş:** 0,12 m/s (geri çekilme 0,10). "Hızlı olmak zorunda değil, yavaş manevralarla kurtarsın" (kullanıcı).
5. **Çıkış girişin tersi olur, geri geri çıkılmaz** (kullanıcı): asansör önünde yerinde dönüp ileri çıkılır. Çıkış hattı mutlaka kapı eksenine oturmalıdır.
6. **Çıkışta kapı ekseni ara noktası:** Kapı noktasından 1,5 m içerideki eksen noktasına (`room_door_pass_m`) önce GatePass, orada yanal sapma ≤ 0,15 m (`exit_axis_tol_m`) kontrol edilir, aşılırsa kapıya girilmez, sonra ara noktadan eksen boyunca kapının 1 m dışına (`exit_outside_m`) çıkılır.
7. **Hat başı sabit nominal noktadan değil, eksenle bağlantılı seçilir:** nav hedefi toleransı (0,15 m) hattı eksenin dışına çıkarabilir.
8. **Yan pay 0,015 m** (kullanıcı seçimi, yan pay sorusu).

## 5. Önemli parametreler

Hepsi `config/elevator_scenario.yaml` ve `navigation/config/recovery.yaml` içinde. Değerlerin çoğu tahmindir ve sahada kalibre edilmedi.

| Parametre | Değer |
|---|---|
| `room_door_back_m` | 1,0 m |
| `room_door_pass_m` | 1,5 m |
| `room_door_speed_mps` | 0,12 |
| `room_door_max_attempts` | 3 |
| `retreat_speed_mps` | 0,10 |
| `exit_inside_m` | 1,8 m (yalnızca `exit_room`) |
| `exit_outside_m` | 1,0 m |
| `exit_axis_tol_m` | 0,15 m |
| `pivot_max_rad_s` / `pivot_min_rad_s` | 0,3 / 0,1 |
| `pivot_tolerance_rad` | 0,08 |
| `stop_clearance_m` | 0,40 m (kabin, gövde ön kenarı) |
| `gate_abort_shift` / `gate_abort_heading` | 0,25 m / 0,6 rad |
| `gate_max_curvature` | 0,25 1/m |
| `gate_timeout` | 150 sn |

## 6. Açık konular ve riskler

- **Tam tur denenmedi.** Ara noktadan kapıya girerken yanal düzeltme yine gerekecek. İlk denemede e-stop elde olmalı.
- Eksen kontrolü 0,15 m'ye izin veriyor, kapı payı yaklaşık 5 cm. Lidar ortalaması dar odada yaklaşık 20 cm kaydırabiliyor (GO_ELEVATOR'da görüldü). Kayma olursa kontrol senaryoyu durdurur, istenen güvenli davranış.
- **PIVOT_OUT sırasında monitör devre dışı.** 60x60 gövde dar odada dönerken köşeleri taşar; ilk denemede izleyin.
- Kabin girişi (`ENTER_ELEVATOR`, 40 cm'de durma) kodlu, hiç denenmedi. Asansör kapısının açık olduğu denetlenmiyor.
- Geri gidiş arka lidara kör ve sirenli değil; geri çekilme (RETREAT_ROOM) bunu kullanıyor.
- Monitör payları kapı için gevşetildi (`recovery_drive_margin_front`, `recovery_margin_side`); kapı dışı kurtarma manevralarını da etkiler.
- Manager ve senaryo aynı `/plc/field_mode` konusuna yazıyor; çakışma beklenmiyor ama denenmedi.
- `exit_room`, `round_trip`, PLC pivot ve PIVOT_OUT kodları commit edilmedi.
