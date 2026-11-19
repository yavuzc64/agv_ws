# agv_manager davranışı

Saha operatörü ve geliştirici için: manager hangi durumda ne yapar. Parametrelerin tamamı ve gerekçeleri `config/manager.yaml` yorumlarındadır.

## Modlar ve ışıklar

| Mod | Ne zaman | Işık (TAHMİN) | Görev |
|---|---|---|---|
| BOOT | gruplar ilk kez açılıyor; e-stop sonrası uyuyan gruplar açılıyor | mavi | askıda |
| IDLE | hazır | yeşil | yok |
| MANUAL | kol silahlı (`/cmd_vel_teleop` taze) | beyaz | askıda |
| NAVIGATING | görev sürüyor | yeşil+mavi | sürer |
| RECOVERING | kurtarma, oturma ya da yeniden konumlanma | kırmızı+yeşil | sürer |
| HELP | kilitli yardım çağrısı (onay ister) ya da motor gücü kesik (onaysız) | kırmızı | iptal / askıda |
| FAULT | bir grup sağlıksız, yeniden başlatılıyor | kırmızı+mavi | askıda |

## Kol (gamepad)

R1 ile kol silahlanınca udp_teleop sıfır dahil sürekli yayın yapar; mod MANUAL olur ve görev askıya alınır (`TASK_SUSPENDED`). Options ile bırakınca konu susar; `manual_resume_delay_s` (3 s) sonra mevcut pozdan yeniden plan yapılıp hedefe devam edilir. Askı `suspend_max_s` (600 s) sürerse görev iptal edilir. Askıdaki hedefi bırakmak: `ros2 service call /agv_manager/cancel std_srvs/srv/Trigger`.

Kısıt: kol bağlantısı silahlıyken koparsa udp_teleop LINK HOLD'da sıfır yayınlamaya devam eder (`link_hold_s: -1`); kol geri gelip Options'a basılana kadar MANUAL sürer.

## E-stop (motor gücü)

E-stop motoru ve Roboteq sürücüsünü birlikte keser. `roboteq_driver` düğümü canlıyken `/wheel_odom` 1 s susarsa:

1. Mod HELP, yalnız kırmızı; onay gerekmez. Görev askıya alınır, `suspend_max_s` işlemez.
2. Son oturmuş AMCL pozu kaydedilir. drive grubu yeniden başlatılmaz; sürücü 1 s'de bir kendisi bağlanmayı dener.
3. EKF'yi `localization/standstill_guard` sıfır hızla sabit tutar.
4. 60 s sürerse navigation ve localization kapatılır (`GROUP_SLEEPING`).
5. Teker verisi 1 s taze gelince uyuyan gruplar açılır (BOOT), navigasyon kayıtlı pozla açılır, görev sürer.

## Lokalizasyon kaybı

Sürüşte 2 Hz'de son tarama `map → base_link` pozunda haritaya oturtulur (`/agv_manager/scan_match`). Uyum 3 s boyunca %25 altında kalırsa:

1. İzleme kesilir (`TASK_RELOCALIZE`, mod RECOVERING). AMCL'den hareketsiz güncelleme istenir.
2. Tahmin çevresinde ızgara araması yapılır (±0.5 m, ±20°). Uyumu %10 artırıp %45'i geçen poz `/initialpose`'a verilir; koridorda eşit adaylardan tahmine en yakını seçilir.
3. 3 s içinde düzelmezse `agv_recovery` yavaşça 360° döner; dönerken 2 s'de bir yeniden aranır.
4. Uyum 1 s %45 üstünde kalınca dönüş kesilir ve yeniden planlanır. Dönüş de yetmezse ya da bir hedefte 3. kayıptan sonra HELP.

Eşikler TAHMİN; sahada `/agv_manager/scan_match` izlenerek ayarlanır (`SAHA_TESTLERI.md` 3B).

## Açılış

Kayıtlı poz (aynı kat ve harita, 10 günden yeni, tarama o pozda %20 oturuyor) varsa kendisi verilir; yoksa `message` "baslangic pozu bekleniyor" der: RViz 2D Pose Estimate. Navigasyon AMCL pozu gelince kendiliğinden açılır.
