# odom_calibration

AGV zemin testlerinin (`GROUND_TESTS.md` T1–T8) yürütülebilir hâli. Odometri geri beslemeli bir
koşucu aracı hedef mesafeye ya da açıya sürer ve kendisi durdurur. Her koşuyu CSV ve JSON olarak
kaydeder, operatörden fiziksel ölçümleri ister ve kalibrasyon önerisini hesaplar. İnternetsiz
çalışır: yalnızca standart kütüphane ve rclpy kullanır.

- **Sahada kullanım:** [docs/KULLANIM.md](KULLANIM.md)
- Test planı ve gerekçeler: [GROUND_TESTS.md](GROUND_TESTS.md)

```bash
ros2 run odom_calibration odom_calibration t3          # T1..T8, measure, summary
ros2 run odom_calibration fake_robot                   # motorsuz prova / test için sahte sürücü
```

## Yapı

| Modül | ROS | İçerik |
|---|---|---|
| `calib_math.py` | yok | Saf formüller: tekerlek yarıçapı (mesafe / joint açısı), yarıçap ölçeği, yön ↔ sol/sağ mesafe, `track_width` (iz × odom_dönüş / gerçek_dönüş), başlangıç çerçevesinde poz hatası. |
| `marks.py` | yok | Yerdeki işaretlerden bitiş pozu: `B_sol`/`B_sağ` koordinatlarından orta nokta, yön, merkez kayması; tekerlek mesafesinden x; işaret mesafesi tutarlılık kontrolü (açı ölçer gerekmez). |
| `umbmark.py` | yok | UMBmark: CW/CCW kareyi benzetir, hata kümelerine uyan iz genişliği ve sol/sağ yarıçap oranını Gauss-Newton ile bulur; yakınsama ve kalıntı uyarısı. |
| `wheel_integrator.py` | yok | `/joint_states` açılarından aday geometriyle (sol/sağ ayrı yarıçap) odometri; sürücünün yay modelinin Python karşılığı. |
| `motion.py` | yok | Segment (mesafe/açı/süre), frenleme payı `v²/(2·decel) + v·latency`, sürücü sınırları (`Limits`), komut kontrolü. |
| `safety.py` | yok | Abort koşulları: diagnostics ERROR/fault, `LoopError`/`Stall`, link, odom 0.5 sn, diagnostics 3 sn, uzaklık, süre, hareket yok. |
| `scenarios.py` | yok | T1–T8 koşu listeleri. |
| `pens.py` | yok | T5: iki sabit kalemin lidar okumalarından (mesafe, açı) bitiş pozu; kalem arası mesafe tutarlılığı, kare yoluna mesafe. |
| `pen_session.py` | yok | T5 oturumu: lidar montajı (`robot.yaml` ya da `--lidar-pose`), zincirleme başlangıç okuması (`pens.json`), yol uyarısı, sonradan ölçüm. |
| `calibration.py`, `report.py`, `runlog.py`, `prompts.py` | yok | Öneriler, özet tablosu, CSV/JSON, ölçüm formları (`prompts.py`: `?` ile işaretlerden hesap, `marks.py`'yi kullanır; T5 kalem okumaları `ask_pens`). |
| `runner.py` | rclpy | `RunnerNode`: ön kontrol, `reset_odometry`, 20 Hz `cmd_vel`, kayıt, her çıkışta sıfır komut. |
| `cli.py` | rclpy | Komut satırı ve oturum akışı. |
| `fake_robot.py` | rclpy | `roboteq_node`'un ROS arayüzünü taklit eder; gerçek ve nominal geometri ayrı tutulur. |
| `wheel_node.py` | rclpy | `wheel_calibration`: `/joint_states` → `/calibration/wheel/odom`, canlı ayarlanan geometri, TF yok. |

Sürücü parametreleri (`wheel_radius`, `track_width`, `gear_ratio`, hız ve ivme sınırları) çalışan
sürücüden okunur (`/roboteq_driver/get_parameters`). Okunamazsa varsayılanlar kullanılır ve bu
ekrana yazılır.

## Testler

```bash
colcon test --packages-select odom_calibration && colcon test-result --verbose
```

Testler `test/` altında iki klasöre ayrılır; yalnızca birini çalıştırmak için:

```bash
python3 -m pytest test/unit          # ROS gerekmez, saniyeler sürer
python3 -m pytest test/integration   # sahte robotla, yaklaşık 90 sn (ROS ortamı kaynaklanmış olmalı)
```

`test/unit/` (98 test + 3 lint):
- `test_calib_math.py`: saf formüller;
- `test_motion_safety.py`: segment denetleyicisi, sürücü sınırları, durdurma koşulları;
- `test_scenarios_prompts.py`: T1-T8 senaryoları, ölçüm formları, öneriler, kayıt, özet raporu, `--from`;
- `test_pens.py`: kalem okumalarından poz (zincirli başlangıç, montaj hatasına duyarsızlık, oynamış kalem uyarısı), yol mesafesi, zincir dosyası, sonradan ölçüm;
- `test_marks.py`: işaretlerden poz hesabı (gidiş-dönüş, 2 mm gürültü, yanlış okuma uyarısı), `?` giriş akışı (düz, geri, dönüş, kare, vazgeçme);
- `test_umbmark.py`: benzetilen geometri hatalarının geri bulunması, CW/CCW ayna simetrisi, uyarılar, `umbmark` komutu;
- `test_wheel_integrator.py`: aday geometriyle yeniden entegrasyon (sürücü testleriyle aynı altın değerler);
- `test_copyright.py`, `test_flake8.py`, `test_pep257.py`: `ament_lint` denetimleri (pep257 Google kuralıyla).

`test/integration/` (27 test, yaklaşık 4 dk):
- `test_runner_sim.py` (22): sahte robota karşı koşucu: hedefe varma, gerçek yarıçap ve iz genişliğinin geri bulunması, her abort koşulu, Ctrl+C ve sıfır komutla çıkış, ikinci `cmd_vel` yayıncısının reddi, T8, `--from` ve uçtan uca CLI oturumu;
- `test_wheel_node.py` (4): aday geometri sahte robotun gerçek hareketini 1 cm içinde yeniden üretir, geçersiz parametre reddi;
- `test_umbmark_sim.py` (1): CW ve CCW kareler gerçekten sürülür, gerçek pozdan üretilen iki kalemin lidar okumaları girilir, UMBmark gerçek iz ve yarıçapları geri bulur.

Testler `ROS_DOMAIN_ID=92` ve localhost üzerinde çalışır; aynı makinedeki gerçek sürücüyle karışmaz.
