# Sonraki sohbet için başlangıç istemi

Aşağıdaki bloğu yeni sohbetin ilk mesajı olarak yapıştır. (Karar günlüğü `docs/DECISION_LOG.md`
bilgi tabanı olarak yüklüyse, yine de aşağıdaki dosya yollarını okumasını iste.)

---

```text
Bu iş, ~/agv_ws içindeki AGV projesinde `control` branch'i. Önce şunları dikkatle oku ve uy:
- docs/DECISION_LOG.md (alınan kararlar, ölçülen gerçekler, çalışma tercihlerim, açık işler)
- ENVIRONMENT_RULES.md (dizin yapısı, bağımlılık ve udev kuralları; sıkı uy)
- src/hardware/roboteq_driver/docs/API.md ve README.md (sürücü arayüzü)
- src/hardware/roboteq_driver/docs/GROUND_TESTS.md (zemin testi planı: sahada ne yapılacak, ne ölçülecek)

GÖREV: GROUND_TESTS.md'deki test senaryolarını YÜRÜTÜLEBİLİR KOD olarak yaz. Doküman yazmak yetmez;
ben senaryoları sahada çalıştırıp çıktıları kaydedeceğim, sonra kalibrasyonu seninle tamamlayacağız.

Tasarım (karar günlüğündeki sürücü arayüzüne dayanır; önce planı bana 10 satırda özetle, onayımla başla):
1. Yeni paket `src/localization/odom_calibration` (ament_python, standart kütüphane + rclpy,
   `ENVIRONMENT_RULES.md`'ye göre yer: "odometry packages" katmanı). `ros2 run odom_calibration odom_calibration <test> ...`
   biçiminde tek CLI.
2. Odometri GERİ BESLEMELİ koşucu: hedef mesafeye/açıya `/odom` ile gider ve kendisi durur
   (yavaşlama payı: v²/(2·decel) + gecikme), böylece her tekrar aynı. `cmd_vel`'i 20 Hz yayınlar.
3. GÜVENLİK ABORT'LARI (hepsi anında sıfır komut): `/diagnostics` ERROR ya da fault bayrağı, `LoopError`/`Stall`,
   link `Running` değil, odom 0.5 sn gelmedi, başlangıçtan uzaklık sınırı (varsayılan 4.5 m), test süre
   sınırı, Ctrl+C. `finally` her zaman sıfır komut gönderir. Hız > 0.45 m/s `--allow-fast` olmadan reddedilir.
4. Senaryolar (GROUND_TESTS.md ile aynı kodlar): T1 durağan, T2 hız basamakları, T3 düz mesafe (ileri/geri),
   T4 yerinde dönüş (CW/CCW), T5 UMBmark kare (CW/CCW tur), T6 hız bağımlılığı, T7 sabit yarıçaplı daire,
   T8 durma testleri (komut kesme, e-stop servisi). Elle sürüş (M) hariç.
5. Her koşu: `reset_odometry` servisi, `~/agv_ws/test_logs/<oturum>/<test>_<n>.csv` (zaman, odom x/y/yaw/v/w,
   komut, joint_states, diagnostics motor_rpm/akım/bayraklar) + `.json` özet. Sonra operatörden FİZİKSEL ölçümleri
   etkileşimli ister (dört nokta işaretleme: sol/sağ mesafe, bitiş yönü, gerçek dönüş vb.; `--no-prompt` ile atlanır)
   ve kalibrasyon önerisini hesaplayıp `results.jsonl`'e ekler.
6. `calib_math.py` saf fonksiyonlar (ROS'suz): tekerlek yarıçapları (ölçülen mesafe / joint açısı),
   yarıçap ölçeği, `track_width` (= track · odom_dönüş / gerçek_dönüş), sol/sağ oranı (heading sapmasından),
   başlangıç çerçevesinde poz hatası. UMBmark formülünü YAZMA: işaret kuralını ölçümlerle birlikte teyit edeceğiz.
7. Testler (pytest): calib_math, ve rclpy ile sahte bir robot düğümüne (cmd_vel → odom, ivme/zaman aşımı
   simüle eder) karşı koşucunun hedefe varması, abort koşulları ve zero-on-exit. Ayrıca sahte controller
   (`build/roboteq_driver/fake_roboteq`) + `roboteq_node` ile uçtan uca denesin.

KURALLAR:
- GERÇEK MOTORA DOKUNMA. Motoru çalıştırmadan önce açıkça haber ver ve onayımı bekle (e-stop elimde olduğunu
  teyit ettir). Her motor testi ayrı onay. Burada yalnızca sahte controller kullan.
- Commit mesajlarında Co-Authored-By satırı OLMASIN. Ben "commit at" demeden commit atma.
- `sudo` yok; gerekirse komutu bana ver. `pkill -f`/`pgrep -f` kullanma (kabuğunu öldürüyor); PID ya da tam yol eşle.
- Kod ve commit mesajı İngilizce, dokümanlar Türkçe. Mutlak yol / sabit seri port yok.
- İş 15 dakikayı aşacaksa önce söyle. Emin olmadığın formülü uydurma, "birlikte teyit edelim" de.
- `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release` temiz derlenmeli, `colcon test` geçmeli.
- manual_drive.launch.py'de benim yaptığım, commit'lenmemiş bir değişiklik olabilir: dokunma, commit'e katma.

Çıktı olarak: yeni paket, testler, `GROUND_TESTS.md`'ye "komut" bölümünü bu CLI'a göre güncelle,
ve saha için kısa bir "ilk koşu" talimatı.
```

---

## Notlar (istemi çalıştırmadan önce)

- `git status` ile `GROUND_TESTS.md`, `.gitignore`, `docs/` ve `manual_drive.launch.py` değişikliklerinin
  durumuna bak; istersen önce commit at.
- Robot hâlâ `10.42.0.225` ise ve UDP testi yapılacaksa 192.168.1.14 ayarını senin yapman gerekir.
- Zemin testlerine geçmeden önce `agv-alici.service`'in `disabled` olduğundan emin ol.
