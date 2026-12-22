# CustomNav v4 saha testleri

Bu belge v4 fazlarının (17–22) saha testlerini anlatır. Her test kısa adımlardan oluşur. Her adımda ne yapacağın ve ne görmen gerektiği yazılıdır.

Eski v3 maddeleri `SAHA_TESTLERI.md` içinde durur. Bu belgenin sonunda onların kısa listesi de var.

## 1. Önce bunları oku

### Güvenlik kuralları
- E-stop her zaman elinin altında olsun.
- Robotu açık ve boş bir alanda dene. Çevrede insan olmasın.
- Otonom hız tavanı **0.40 m/s**. Geniş modda **0.60 m/s**. Geçit manevrası **0.15 m/s**. Geçit çıkışı **0.10 m/s**.
- Hız ve süre belirtilmeden motor çalıştırma.
- PLC'ye yazan testlerden önce kendine sor: robot askıda mı, e-stop basılı mı?
- Bir test başarısız olursa dur. Notunu yaz. Sonraki teste geçme.

### Ortam
Her terminalde şunu çalıştır:

```bash
export ROS_DOMAIN_ID=42
source ~/agv_ws/install/setup.bash
```

Bilgisayarda deneme yapıyorsan (robot yokken) başka bir domain kullan, örneğin 94.

### Açılış
Terminal 1 (sistem):
```bash
ros2 launch bringup autonomy.launch.py
```

Terminal 2 (web konsolu):
```bash
ros2 launch agv_console agv_console.launch.py
```

Tarayıcıdan aç: `http://<robot-ip>:8090/`

### Kayıt almak
Sürüş testlerinde kayıt (bag) al:
```bash
ros2 launch navigation record_route.launch.py route_name:=v4_test_1
```
Dosyalar `~/agv_ws/test_logs/` altına yazılır.

### Genel işaretler
- **Geçti**: Beklenen sonucu gördün.
- **Kaldı**: Beklenen sonuç yok. Ne gördüğünü yaz.
- Her tablonun son sütununda kutu var. Geçtiyse işaretle.

---

## 2. Faz 17: Harita paketi ve adrese git

Amaç: Navigasyon haritayı editörden değil, yayınlanmış paketten okur. Adrese gidiş çalışır.

### Ön koşul
- Editörde `deneme_4_temiz` haritası içe aktarılmış olsun.
- Editörde en az bir hedef noktası (`goal`) olsun. İstersen `properties.room` alanına oda numarası yaz.

### Testler

| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 17.1 | `ros2 run navigation publish_map deneme_4_temiz --as deneme_4_temiz --floor 0` | `yayinlandi: ... maps/nav/deneme_4_temiz` yazısı. Uyarı varsa oku. | |
| 17.2 | Sistemi aç. Manager günlüğüne bak. | `harita paketi: deneme_4_temiz@... (kat 0)` satırı var. | |
| 17.3 | Konsolu aç. Haritaya bak. | Harita görünür. Üstte `deneme_4_temiz · kat 0` yazar. | |
| 17.4 | Adres listesini aç. | Editörde koyduğun noktalar listede var. | |
| 17.5 | Adres seç, "Adrese git" bas. Robot hareket eder. **E-stop elde.** | Robot adrese gider. Görev `FOLLOW`, sonra `DONE` olur. | |
| 17.6 | Oda numarasıyla dene: `ros2 service call /agv_manager/go_to_address agv_nav_msgs/srv/GoToAddress "{address: '204'}"` | Aynı adrese gider. | |
| 17.7 | Olmayan adres yaz. | `accepted: false` ve "adres bulunamadi" mesajı. | |
| 17.8 | Editörde bir değişiklik yap. Yeniden yayınla. IDLE iken `ros2 service call /agv_manager/reload_map std_srvs/srv/Trigger` çalıştır. | Navigasyon yeniden açılır. İlk poz beklenir. Yeni adres listeye gelir. | |
| 17.9 | Görev sürerken `reload_map` çağır. | Reddedilir ("harita yuklenemez: mod ..."). | |

### Maske ve bölge katmanları
Editörde katmanları şablondan aç. Etiket (`purpose`) kendiliğinden yazılır: `keepout` (Girilmez), `speed_limit` (Yavaş), `safe` (Güvenli, hızlı bölge). Geçit için `purpose: gate` elle yazılır. Yayınla ve `reload_map` çağır.

| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 17.10 | Küçük bir `keepout` bölgesi çiz. | Konsolda kırmızı bölge. Robotun planı bölgeye girmez. | |
| 17.11 | Bir `speed` bölgesi çiz (örneğin %50). Bölgeden geç. | Robot bölgede yavaşlar. | |

---

## 3. Faz 18: Izlenen yol ve A* ölçümü

Amaç: Robotun izlediği yol tek topic'te görünür. A* yolunun köşeliliği ölçülür.

| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 18.1 | RViz'i aç (`customnav_remote`). "Izlenen yol" katmanına bak. Normal bir hedef ver. | Turuncu yol robotun gideceği yolu gösterir. | |
| 18.2 | Yolun ortasına kutu koy. Robot durur. Bekle. | 8 saniye sonra dolaşma başlar. Turuncu yol kutunun yanından geçer. | |
| 18.3 | Görev bitince yola bak. | Turuncu yol silinir. | |

### A* ölçümü
Bunun için 2–3 sürüş kaydı gerekir.

1. Kaydı başlat: `ros2 launch navigation record_route.launch.py route_name:=astar_1`
2. Aynı hedefe 3 kez git. Biri düz koridor, biri dönüşlü olsun.
3. Kaydı durdur.
4. Dosya adlarını bana ver. Ben ölçerim: pivot sayısı, yön hatası, hız düşüşü.

---

## 4. Faz 19: Hokuyo alan modları

Amaç: Hokuyo alan modu duruma göre değişir.

Mod değerleri (PLC register 0):

| Mod | Değer | Anlamı |
|---|---|---|
| Geniş | 1 | Hızlı düz yol için geniş alan |
| Pivot | 2 | Alan kapalı. Robot yerinde döner. |
| Normal | 3 | Yavaş sürüş alanı (~30 cm) |

### Önemli risk
**Pivot modunda PLC güvenlik alanı kapalıdır.** Tek koruma yazılımdaki collision monitor'dür. Bu yüzden pivot testlerini boş alanda yap.

### Bölüm A: Motor gücü kapalı (robot askıda veya e-stop basılı)

| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 19.1 | `ros2 topic echo /plc/field_mode_state` aç. | İlk değer `normal`. | |
| 19.2 | Yeni terminalde: `ros2 topic pub --once /plc/field_mode std_msgs/msg/String "{data: wide}"` | Durum `switching`, yaklaşık 1 sn sonra `wide`. Hokuyo göstergesi geniş alana geçer. | |
| 19.3 | Aynısını `normal` ile yap. | `normal` olur. | |
| 19.4 | `pivot` gönder. Bir daha gönderme. | `pivot` olur. **5 saniye sonra kendiliğinden `normal`'e döner.** | |
| 19.5 | Geçersiz mod gönder (`turbo`). | PLC sürücüsü uyarı verir. Mod değişmez. | |
| 19.6 | PLC ağ kablosunu çek. | Durum `fault:...` olur. Manager alanı FAULT gösterir. Tavan normal (0.40) kalır. | |
| 19.7 | Kabloyu tak. | Durum `normal`'e döner. | |

### Bölüm B: Pivot el sıkışması (motor açık, 0.40 m/s, e-stop elde)

| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 19.8 | Yerinde dönüş gerektiren bir hedef ver. (Robot hedefe ters baksın.) | Robot durur. Alan `PIVOT` olur. Yaklaşık 1.3 sn sonra döner. | |
| 19.9 | Dönüş bitince. | 1 sn içinde alan `NORMAL` olur. Robot ilerler. | |
| 19.10 | Dönerken ve dönüşten sonra günlüğe bak. | `BOXED_IN` veya pivot hatası yok. | |
| 19.11 | Pivot sırasında görevi iptal et. | Alan `NORMAL`'e döner. | |
| 19.12 | Pivot sırasında e-stop'a bas, bırak. | Alan `NORMAL`'e döner. | |

### Bölüm C: Geniş mod ve hız artışı

Ön koşul: Editörde "Güvenli bölge" şablonuyla (`purpose: safe`) bir bölge çizip yayınla. Bölge uzun ve düz bir koridorda olsun.

Geniş mod yalnız şu dört koşul birlikte sağlanınca açılır:
- robot hızlı bölgede,
- hız en az 0.30 m/s,
- dönüş hızı en fazla 0.10 rad/s,
- bu durum 1 saniye boyunca kesintisiz.

Hız 0.25'in altına inerse ya da dönüş 0.20'yi geçerse alan normale döner.

| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 19.13 | Önce 0.50 m/s ile dene. Bölgeye giden bir hedef ver. | Robot hızlanıp düz giderken yaklaşık 1 sn sonra alan `WIDE` olur. Sonra hız tavanı yükselir. | |
| 19.14 | Hızı yavaş yavaş 0.60'a çıkar. | Robot 0.60 m/s'ye çıkar. Sarsıntı yok. | |
| 19.15 | Bölgeden çık. | Önce tavan 0.40'a düşer. Hız inince alan `NORMAL` olur. | |
| 19.15b | Hızlı bölgede dur, yerinde dön, yavaş ilerle. | Alan `WIDE` olmaz. Dönüşte `PIVOT`, yavaşken `NORMAL`. | |
| 19.15c | Hızlı bölgede viraj al. | Dönüş belirginleşince alan `NORMAL`'e döner. Sık sık gidip gelmemeli. | |
| 19.16 | Bölgede ani engel çıkar (kutuyu kaydır). | Monitör durdurur. **Fren mesafesini ölç** (metre). | |
| 19.17 | Gamepad ile test et: L2 boost. | Hız en fazla 0.60 m/s olur. | |

Kaydet: 0.60 m/s hızdan duruş mesafesi: ____ m. Alan değişim süresi: ____ s.

---

## 5. Faz 20: Web konsolu

Amaç: Konsoldan robotu izlemek ve kontrol etmek.

| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 20.1 | Konsolu başka bir bilgisayardan aç. | Harita ve robot görünür. Sağ üstte "Bağlı" yeşil. | |
| 20.2 | "2D Pose Estimate" seç. Haritada tıkla ve yönü sürükle. | Poz verilir. Araç otomatik **Kaydır**'a döner. | |
| 20.3 | "Hedef ver" seç. Sonra **sağ tık** yap. | Seçim iptal olur. Araç **Kaydır**'a döner. | |
| 20.4 | "Hedef ver" seç. Haritada hedef ver (e-stop elde). | Robot gider. Araç Kaydır'a döner. Turuncu yol görünür. | |
| 20.5 | Telemetri kutularına bak. | Motor, PLC, hız, konum, belirsizlik, CPU/RAM dolu. | |
| 20.6 | E-stop'a bas. | "Motor gücü kesik" görünür. Mod `HELP` olur. | |
| 20.7 | E-stop'u bırak. | Mod normale döner. | |
| 20.8 | Katman düğmelerini kapat ve aç. | Katmanlar görünür ve kaybolur. | |
| 20.9 | Karar günlüğünü aç. Bir hedef ver. | Her geçiş bir satır olur (zaman, etiket, neden). | |
| 20.10 | Görev tamamlanınca "Görev geçmişi"ne bak. | Sonuç ve süre yazar. | |

### Kurtarma eylemleri
Robot IDLE olsun. Zaman aşımını 10 sn yap. **Çevre boş ve e-stop elde olsun.**

| # | Eylem | Ne görmelisin | ✔ |
|---|---|---|---|
| 20.11 | Yerinde dön (kurtarma) | Robot yavaşça döner. Karar listesine yazılır. | |
| 20.12 | Konumlan: 90° dönüş | Robot 90° döner. | |
| 20.13 | AMCL hareketsiz güncelleme | Yeni AMCL pozu gelir. Eylem biter. | |
| 20.14 | Costmap'leri temizle | "costmap temizleme istekleri gonderildi". | |
| 20.15 | R1 yeniden deneme | Robot kısa ve yavaş ilerler. | |
| 20.16 | R2 izden geri | Robot son yolu geri izler. Hiç sürülmediyse hemen biter. | |
| 20.17 | R3 salınım | Küçük salınım yapar. "Kurtulma ölçülmedi" der. Bu normal. | |
| 20.18 | R4 sallama | İleri geri kısa darbeler. | |
| 20.19 | R6 tek teker testi | Sol ve sağ tekere darbe verir. | |
| 20.20 | R5 darbe | "R5 darbe kapali" diye reddedilir. **Açma.** Fren mesafesi ölçülmedi. | |
| 20.21 | R7 yardım çağır | Mod `HELP` olur. Kırmızı ışık. | |
| 20.22 | "Yardımı onayla" | HELP kalkar. | |
| 20.23 | Görev varken bir eylem çalıştır. | Reddedilir. | |
| 20.24 | Son 3 kurtarma listesine bak. | Neden, saat, harita, kat ve konum yazar. | |

### Sunucu yükü
| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 20.25 | `ros2 run navigation resource_monitor --interval 2 --csv ~/agv_ws/test_logs/cpu.csv` Konsolu aç ve kapat. | Arayüzün CPU etkisi birkaç %. Kaydet: ____ %. | |
| 20.26 | Konsol sürecini SIGINT ile kapat. | Süreç 1–2 sn içinde kapanır. | |

---

## 6. Faz 21: Geçit manevrası

Amaç: Robot dar kapıdan iki yan engelin ortasından geçer.

### Ön koşul (editörde)
1. Kapıyı kaplayan bir çokgen çiz. Katmanına `purpose: gate` özelliğini yaz.
2. İki `via` noktası koy. Bunlar kapının iki tarafındaki A ve B noktaları.
3. A ve B noktalarının özelliklerine yaz:
   - A: `gate` = çokgenin kimliği, `end` = `a`
   - B: `gate` = çokgenin kimliği, `end` = `b`
4. A pozunun yönü B'ye baksın.
5. A ve B, çokgenin **dışında** olsun.
6. Çokgene isteğe bağlı özellik ekle:
   - `room_side`: hangi taraf oda? (`a` veya `b`, varsayılan `b`)
   - `reach_m`: oda bölgesi uzunluğu (varsayılan 3)
   - `lateral_m`: yarım genişlik (varsayılan 2)
   - `width_m`: kapı genişliği (örneğin 0.90)
7. Yayınla: `ros2 run navigation publish_map ...` ve `reload_map`.
8. Konsolda mor geçit bölgesini ve A, B oklarını gör.

### Güvenlik
- Hız 0.15 m/s. Kapı çevresi boş. **E-stop elde.**
- Kapıda yan boşluk yaklaşık 12.5 cm. Dar. Dikkatli ol.
- Önce kapının geçilebilir olduğunu elle (gamepad) doğrula.

### Testler

| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 21.1 | Robot odanın dışında. Hedefi odanın içine ver. | Karar günlüğünde "gecit rotasi: ... (giris)". Robot giriş noktasına gider. | |
| 21.2 | Giriş noktasında. | Robot yönünü B'ye çevirir. Sonra durum `GATE` olur. | |
| 21.3 | Geçiş sırasında bir kez günlüğe bak. | `progress` artar. `shift` ±3 cm içinde. İki duvar görülür. Monitör durdurmaz. | |
| 21.4 | Geçişten sonra. | `GATE → PLAN → FOLLOW`. Robot odadaki hedefe gider. | |
| 21.5 | Hedef odanın içinde, 3 m² oda. | Plan bulunur. Robot hedefe varır. | |
| 21.6 | Şimdi tersini yap. Robot odada, hedef dışarıda. | Karar: `(cikis)`. Yön A'ya bakar. Manevra aynı çalışır. | |
| 21.7 | Robotu giriş noktasının çok yakınında başlat (25 cm içinde). | Planlama olmadan doğrudan `GATE` başlar. | |
| 21.8 | Kapıda tek yan duvarın görünmediği bir yer dene (kısa kasa). | Robot A→B doğrusuna döner. Sarsıntı yok. | |
| 21.9 | Geçişte bir kenara 3 cm kayık başla. | Robot ortaya gelir. Sapma düşer. | |
| 21.10 | Asansör profili (`/agv_manager/elevator_goal`) ile hedef ver. | Geçit kullanılmaz. | |

### Kayıt
Geçiş sırasında kaydet:
- En büyük yanal sapma: ____ cm
- Monitör kaç kez yavaşlattı: ____
- Geçiş süresi: ____ s

### Ayar gerekirse
`recovery.yaml` içinde:
- `gate_shift_kp`: robot ortaya geç geliyorsa artır.
- `gate_slow_shift`: sık yavaşlıyorsa artır.
- `gate_speed`: yalnız her şey iyiyse artır.

---

## 7. Faz 22: Geçitten kontrollü çıkış

Amaç: Geçitte sorun olursa robot yerinde dönmeden yakın uca çıkar.

Ön koşul: Faz 21 hazır. Hız 0.10 m/s.

### Testler

| # | Ne yap | Ne görmelisin | ✔ |
|---|---|---|---|
| 22.1 | Geçiş ortasında önüne engel koy. | Robot durur. 4 sn ilerleme olmaz. Manevra iptal. Sonra `GATE_EXIT` başlar. Robot yakın uca çıkar. | |
| 22.2 | Çıkıştan sonra. | Yeniden plan. En fazla 2 deneme. Başarısızsa `HELP`. | |
| 22.3 | Robot geçit içindeyken gamepad ile dur. Bırak. | "robot gecit bolgesinde: once cikis" kararı. Önce çıkış, sonra plan. | |
| 22.4 | Robot A'ya yakın ve B'ye bakarken tetikle. | Arkası lidara kör. Robot **geri** A'ya çıkar. Düşük hız. | |
| 22.5 | Robot kapının ortasında, B'ye bakarken tetikle. | Robot ileri B'ye çıkar. | |
| 22.6 | Robotu eksene dik duracak şekilde çevir. | Pivotsuz çıkış yok. Kurtarma başarısız. `HELP`. | |
| 22.7 | HELP'te: gamepad ile elle hizala. "Yardımı onayla" bas. | HELP kalkar. | |
| 22.8 | Konsoldan "Geçitten çık" (robot IDLE, geçit içinde). | Eylem çalışır. Son 3 kurtarmada `GATE_EXIT` yazar. | |
| 22.9 | Geçit dışındayken "Geçitten çık" dene. | Reddedilir. | |
| 22.10 | Geçit içinde e-stop'a bas, bırak. | Güç gelince önce çıkış. Sonra devam. | |
| 22.11 | Çıkış döngüsü: A veya B çokgen içinde mi? | Hayır. İçindeyse döngü olur. Düzelt. | |

### Kayıt
- Çıkış süresi: ____ s
- Geri çıkışta yan sapma: ____ cm

---

## 8. v3'ten kalan maddeler

Bunlar daha önce yazıldı ama sahada denenmedi. Ayrıntısı `SAHA_TESTLERI.md` içinde.

| Kod | Konu | Kısa tarif |
|---|---|---|
| 1.7 | Gamepad sonrası devam | Hedefe giderken gamepad al, bırak. 3 sn sonra görev devam eder. |
| 1.8 | E-stop 10 sn | E-stop bas, 10 sn bekle, bırak. Kırmızı ışık. Sonra devam. |
| 1.9 | E-stop 2 dk | 60 sn sonra gruplar uyur. Bırakınca açılır ve devam eder. Roboteq fault verirse not et. |
| 3B | Poz kaybı | Dönüşte poz kayıyor mu? Bag al. Yanlış poz verince yeniden konumlanma çalışır mı? |
| 3C | Engelden dolaşma | Kutu koy. 8 sn sonra dolaşır. İnsan 3–5 sn durursa dolaşmaz. |

---

## 9. Ölçülecek değerler (özet)

Testlerden şunları not al. Sonra ayarlara yazılır.

| Değer | Nerede kullanılır |
|---|---|
| 0.60 m/s duruş mesafesi | `collision_monitor.yaml` `decel`, `local_planner.yaml` ivmeler |
| Hokuyo alan değişim süresi | `plc.yaml` `field_mode_switch_time` |
| PLC kopunca modun ne olduğu (zaman aşımı) | `plc.yaml` `field_mode_pivot_timeout` |
| Geçitte yanal sapma | `recovery.yaml` `gate_shift_kp`, `gate_slow_shift` |
| Geçit süresi | `recovery.yaml` `gate_speed` |
| Çıkış süresi | `recovery.yaml` `gate_exit_speed` |
| Arayüz CPU maliyeti | karar için not |
| A* köşeliliği (bag) | yumuşatıcı kararı |

## 10. Sorun olursa

| Belirti | Ne yap |
|---|---|
| Sistem `HELP` modunda | Nedeni konsolda "Neden" alanından oku. Çözünce "Yardımı onayla". |
| Motor gücü kesik görünüyor | E-stop basılı mı? Sürücü gücü açık mı? |
| Konsol "Bağlantı yok" | `agv_console` açık mı? Aynı domain mı (42)? |
| Geçit rotası hiç başlamıyor | Geçit yayınlandı mı? `purpose: gate` ve `via` uçları tam mı? `reload_map` çağırdın mı? |
| Robot kapıda durup duruyor | Monitör durduruyor olabilir. `/agv_collision_monitor/state` bak. |
| Alan modu `FAULT` | PLC bağlantısını kontrol et. |
