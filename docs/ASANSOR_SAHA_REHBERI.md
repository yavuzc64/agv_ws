# Asansör saha rehberi (internetsiz, adım adım)

**BLUF:** Haritada üç nokta düzeltilir (`door_out`, `door_in`, `front`), `route` silinir, harita yayınlanır, otonomi ve konsol açılır, panelden aşama aşama denenir. Bu dosya sahada tek başına yeterli olacak şekilde yazıldı. Karar kaydı: `docs/DECISION_LOG.md` K27. İlk saha koşusu (2026-12-02): oda ve kabine biniş çalıştı; kabinde dönüş, lidar robotun kendi gövdesini engel saydığı için (0,19 m) yapılamadı. Gövde filtresi eklendi, henüz sahada denenmedi.

## 1. Harita noktaları (yayın `a0bd7b8154e9`, revizyon r0012 ölçümüne göre)

Ölçüm (haritadan): oda kapısı aralığı 0,73-0,82 m, kasa kalınlığı eksen boyunca yaklaşık 0,4 → 0,85 m arası. Asansör kapısı `front` noktasının tam üstünde başlıyor (aralık 0,58-0,92 m). Bu yüzden eski `door_in` hâlâ kapı aralığındaydı ve eski `front` asansör kapısının içindeydi.

| Nokta | x | y | yaw rad (derece) | Değişiklik |
|---|---|---|---|---|
| `door_out` | 2.665 | 2.328 | 2.124 (121.7) | Kapıdan 1,0 m geri çekildi (eski nokta kapıya 0,35 m idi) |
| `door_in` | 1.693 | 3.902 | 2.124 (121.7) | Kapı aralığının 0,4 m ötesine; yönü `door_out` ile aynı |
| `route` | - | - | - | **Sil**: `door_in` ile `front` arası 0,5 m, ara nokta gerekmiyor |
| `front` | 1.330 | 4.167 | -2.712 (-155.4) | Asansör kapısından 0,5 m geriye (eski nokta kapı aralığındaydı) |
| `cabin` | -0.665 | 3.263 | değişmez | `front` ekseni üzerinde kalır |

Editörde: noktayı seçin, panelde x, y ve yönü elle yazın (x ve y metre, **Yön alanı derece**; tabloda parantez içindeki değeri yazın), kaydedin, revizyonu etkinleştirin. Doğrulama (haritadan): `door_in` ve `cabin` eksenden 5 cm'den az sapar, en yakın duvar `door_in`'e 0,45 m, `front`'a 0,65 m.

Sahada şeritle ölç: oda kapısı aralığı, asansör kapısı aralığı, kabin genişliği ve derinliği.

## 2. Yayınlama

```bash
cd ~/agv_ws && source install/setup.bash
ros2 run navigation publish_map zemin --as zemin --floor 0
ls maps/nav/zemin          # elevators.yaml olmalı
```

Koridor uyarısı gelmemeli (`route` silindiği için). Hata verirse mesaj sorunlu noktayı söyler.

## 3. Açılış (robot PC, ROS_DOMAIN_ID=42)

```bash
cd ~/agv_ws && source install/setup.bash && export ROS_DOMAIN_ID=42
scripts/autonomy_ctl.sh console-stop        # eski konsol açıksa
scripts/autonomy_ctl.sh start               # manager, navigasyon, asansör yürütücüsü
scripts/autonomy_ctl.sh status
scripts/autonomy_ctl.sh console-start 8090
```

Laptop robotla aynı ağda (modem/access point) olmalı; internet gerekmez, yazı tipleri yereldir. Tarayıcı: `http://<robot-ip>:8090/` (Ctrl+Shift+R). Poz ver (2D Pose Estimate), manager `IDLE` olsun. Yeni harita ilk kez yükleniyorsa `ros2 service call /agv_manager/reload_map std_srvs/srv/Trigger` (yalnız IDLE iken).

Kontrol: konsolda "Asansör paneli" aç; listede `asansor1` görünmeli. Görünmüyorsa paket yüklenmemiştir (bölüm 2 ve reload_map).

## 4. Denemeler (MOTOR SÜRER; e-stop elde, robotu izleyen biri, kabin ve oda boş)

Hızlar: Nav2 en çok 0,40 m/s; kapı 0,12; oda içi 0,15; kabine giriş 0,30 (önde 80 cm kalınca 0,15); kabinden çıkış 0,15; geri çekilme 0,10; dönüş en çok 0,3 rad/s.

1. Kuru: motor gücü kesik, "Asansöre git". Reddedilmeli ya da ilerlememeli.
2. Robotu oda kapısı dışına yakın (5-6 m) bir yere koy, poz ver, "Asansöre git". Beklenen: Nav2 `door_out`a gider, durur, ışık/mod ELEVATOR olur, oda kapısından geçer, `front`ta panel "Kapı açık, gir" bekler.
3. Asansör kapısı açıkken "Kapı açık, gir": kabine girer, önde 40 cm kalınca ya da kabin noktasında durur; panel "Kata gelindi, çık".
4. "Kata gelindi, çık": boşluk kontrolü, yerinde dönüş, kabinden çıkış, odadan çıkış, `door_out`ta biter, mod IDLE.
5. Kesintiler: her aşamada bir kez "İptal", bir kez kol devralma sonra "Devam et".

Bir adım başarısız olursa dur, panelde mesajı ve `scripts/autonomy_ctl.sh logs` çıktısını kaydet. Durdurma: panelde İptal ya da e-stop.

## Kayıtlar (bag)

Yürütücünün sürdüğü her aşama ayrı bir bag'e yazılır: `test_logs/elevator_bags/<tarih>_{odaya_giris,binis,kabin_cikis,odadan_cikis}` (yanında `.log`). Onay beklerken ve Nav2 sürerken kayıt yoktur. Her aşamada hareketten önce en az 2 sn beklenir (`start_delay_s`; kayıt açılmadıysa en fazla 5 sn daha). Onaydan harekete toplam süre devirle birlikte yaklaşık 4-5 sn. Kapatmak için `config/elevator.yaml` `bag_enabled: false`.

## Kabinde dönüş sınırı (2026-12-02)

`front` 1.330, 4.167 ve `cabin` -0.665, 3.263 (robotun soluna 6 cm, kabin 10 cm daha derin). `pivot_radius_m` kullanıcı kararıyla **0,35**: gövde köşesi 0,424 m süpürdüğü için bu kontrol artık köşe temasını önlemez; dönüşü e-stop elde izleyin.

## 5. Kapatma

```bash
scripts/autonomy_ctl.sh console-stop
scripts/autonomy_ctl.sh stop        # 40 sn kadar sürebilir
```

Kayıtlar: `test_logs/autonomy/`.
