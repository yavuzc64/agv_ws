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
| `calib_math.py` | yok | Saf formüller: tekerlek yarıçapı (mesafe / joint açısı), yarıçap ölçeği, yön ↔ sol/sağ mesafe, `track_width` (iz × odom_dönüş / gerçek_dönüş), başlangıç çerçevesinde poz hatası. **UMBmark yok** (işaret kuralı ölçümle teyit edilecek). |
| `motion.py` | yok | Segment (mesafe/açı/süre), frenleme payı `v²/(2·decel) + v·latency`, sürücü sınırları (`Limits`), komut kontrolü. |
| `safety.py` | yok | Abort koşulları: diagnostics ERROR/fault, `LoopError`/`Stall`, link, odom 0.5 sn, diagnostics 3 sn, uzaklık, süre, hareket yok. |
| `scenarios.py` | yok | T1–T8 koşu listeleri. |
| `calibration.py`, `report.py`, `runlog.py`, `prompts.py` | yok | Öneriler, özet tablosu, CSV/JSON, ölçüm formları. |
| `runner.py` | rclpy | `RunnerNode`: ön kontrol, `reset_odometry`, 20 Hz `cmd_vel`, kayıt, her çıkışta sıfır komut. |
| `cli.py` | rclpy | Komut satırı ve oturum akışı. |
| `fake_robot.py` | rclpy | `roboteq_node`'un ROS arayüzünü taklit eder; gerçek ve nominal geometri ayrı tutulur. |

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

`test/unit/` (54 test + 3 lint):
- `test_calib_math.py`: saf formüller;
- `test_motion_safety.py`: segment denetleyicisi, sürücü sınırları, durdurma koşulları;
- `test_scenarios_prompts.py`: T1-T8 senaryoları, ölçüm formları, öneriler, kayıt ve özet raporu;
- `test_copyright.py`, `test_flake8.py`, `test_pep257.py`: `ament_lint` denetimleri (pep257 Google kuralıyla).

`test/integration/` (21 test, `test_runner_sim.py`): sahte robota karşı koşucu: hedefe varma, gerçek
yarıçap ve iz genişliğinin geri bulunması, her abort koşulu, Ctrl+C ve sıfır komutla çıkış, ikinci
`cmd_vel` yayıncısının reddi, T8 ve uçtan uca CLI oturumu.

Testler `ROS_DOMAIN_ID=92` ve localhost üzerinde çalışır; aynı makinedeki gerçek sürücüyle karışmaz.
