# odom_calibration

AGV zemin testlerinin (`GROUND_TESTS.md` T1–T8) yürütülebilir hâli. Odometri geri beslemeli bir
koşucu aracı hedef mesafeye ya da açıya sürer ve kendisi durdurur. Her koşuyu CSV ve JSON olarak
kaydeder, operatörden fiziksel ölçümleri ister ve kalibrasyon önerisini hesaplar. İnternetsiz
çalışır: yalnızca standart kütüphane ve rclpy kullanır.

- **Sahada kullanım:** [docs/KULLANIM.md](docs/KULLANIM.md)
- Test planı ve gerekçeler: [../../hardware/roboteq_driver/docs/GROUND_TESTS.md](../../hardware/roboteq_driver/docs/GROUND_TESTS.md)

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

75 test:
- saf matematik, segment ve güvenlik mantığı, senaryolar, öneriler;
- sahte robota karşı koşucu: hedefe varma, gerçek yarıçap ve iz genişliğinin geri bulunması, her abort koşulu, Ctrl+C ve sıfır komutla çıkış, ikinci `cmd_vel` yayıncısının reddi, T8;
- uçtan uca CLI oturumu.

Testler `ROS_DOMAIN_ID=92` ve localhost üzerinde çalışır; aynı makinedeki gerçek sürücüyle karışmaz.
