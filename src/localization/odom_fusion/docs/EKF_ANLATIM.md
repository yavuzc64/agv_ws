# EKF: tekerlek odometrisi + D455 jiroskobu

**BLUF:** EKF, tekerleğin ve jiroskobun yaw hızını ağırlıklı ortalar; ağırlıklar kovaryanslardır. Bugünkü ayarla yaw hızı
fiilen jiroskoptan gelir (tekerlek yaw'ı ~%0-11 pay alır), ileri hız (vx) tekerlekten gelir. Jiroskobun bias'ı filtrenin
durum vektöründe olmadığı için `imu_preprocess` araç dururken bias'ı izler ve çıkarır; bu olmadan duran araçta yaw dakikada
**-8.7 derece** kayar.

## Nasıl çalışır

- **Tahmin:** her adımda son hızla poz ileri taşınır; belirsizlik süreç gürültüsü Q kadar büyür (`ekf.yaml`).
- **Düzeltme:** ölçüm gelince tahminle farkı (inovasyon) alınır; ölçüm, R'sinin tahmin belirsizliğine oranıyla ağırlıklanır.
  R küçükse ölçüme çok güvenilir. R'ler mesajın kovaryans alanından okunur; sürücü tekerleğe yaw hızı için 0.01 yazar.
- Girdiler yalnız hızdır (vx, yaw hızı); mutlak poz yoktur, `odom` çerçevesi zamanla kayar. Mutlak düzeltmeyi `map -> odom`
  (slam_toolbox) yapacak.

## Ölçülen değerler (2026-11-08)

| Değer | Ölçüm | Nereye yazıldı |
|---|---|---|
| Jiroskop bias | -0.00250 ile -0.00256 rad/s (6 ölçüm); sabah -0.00274 (kamera ısınmadan) | `imu_preprocess.yaml` başlangıç değeri |
| Jiroskop örnek gürültüsü | std 0.0028 rad/s (7.7e-6) | `gyro_variance` 1.5e-5 (iki kat pay) |
| Tekerlek - jiroskop farkı, dönüşte | std 0.0108 rad/s (tekerlek gürültüsü baskın) | sürücü 0.01 yazıyor, ölçülen 1.2e-4 |
| Zaman farkı tekerlek/jiroskop | -20 ile 0 ms arası (sığ en iyi) | düzeltme yok |
| Ölçek (tekerlek / jiroskop), T4 6 koşu | 1.002 +- 0.006 | `gyro_scale_z: 1.0` |

## Çevrimdışı deneme (T4_4..T4_7 bag'i, 2 tur yerinde dönüş x 4, aralarda duruş)

Gerçek `ekf_node` bag'den oynatıldı (`use_sim_time`); duran araçta yaw kayması [derece/dakika] ve koşu başına yaw [derece]:

| Varyant | T4_4 | T4_5 | T4_6 | T4_7 | Duruşta kayma |
|---|---|---|---|---|---|
| Tekerlek odometrisi | +721.9 | -721.9 | +721.9 | -722.2 | - |
| Jiroskop (bias düzeltilmiş) | +721.5 | -717.9 | +718.4 | -716.7 | - |
| EKF yalnız tekerlek | +721.1 | -720.9 | +720.4 | -720.7 | 0.00 |
| EKF ham jiroskop (bias yok) | +717.3 | -722.1 | +714.3 | -720.8 | **-8.67** |
| EKF düzeltilmiş jiroskop, sürücü kovaryansı | +721.5 | -717.9 | +718.4 | -716.6 | -0.02 |
| EKF düzeltilmiş jiroskop, ölçülen kovaryans | +721.5 | -718.1 | +718.6 | -716.9 | -0.01 |
| EKF, bias izleyici 0'dan başlıyor | +720.6 | -718.8 | +718.1 | -717.2 | -1.14 (öğreniyor) |

- Sürücü kovaryansı ile ölçülen kovaryans arasındaki fark +-0.2 derece, bu yüzden sürücü ayarı değiştirilmedi.
- Gerçek dönüşün hangisine yakın olduğunu bu veri söylemez (kalem referansı yok); T5 benzeri saha koşusuyla ölçülecek.

## Adaptif katman (AEKF): `slip_gate`

`robot_localization` kovaryansı çalışırken uyarlamaz ama her mesajın kovaryansını okur. `slip_gate` EKF'nin önüne konur:
tekerlek ile jiroskobun yaw hızı farkının kısa pencere ortalamasına bakar (NIS = (ortalama / sigma)^2); eşik aşılınca
tekerlek yaw hızı varyansını x100, ileri hız varyansını x10 büyütür. Normal durumda ölçülen yaw varyansını (1.2e-4) yazar.
`localization.launch.py ... adaptive:=true` ile açılır (varsayılan kapalı).

**Önemli bulgu:** fark beyaz gürültü değil. Ardışık örnek korelasyonu 0.92, 0.2 sn sonra 0.33 (tekerlek hızı yavaş
dalgalanıyor). 0.2 sn ortalamanın gerçek sigması 0.0081 rad/s, beyaz gürültü varsayımı 0.003 verirdi. Bu varsayımla
yazılan ilk sürüm patinaj yokken sürenin %33-42'sinde alarm veriyordu; ölçülen sigma ile 6 sigma (NIS 36) eşiğinde
0 yanlış alarm.

| Deney (T4 bag'i, sentetik patinaj: tekerlek yaw hızı x1.35, 6 sn, T4_4 ve T4_5) | T4_4 hata | T4_5 hata |
|---|---|---|
| EKF, sürücü kovaryansı (tekerlek zaten ~yok sayılıyor) | +0.04° | -0.09° |
| EKF, ölçülen kovaryans (tekerleğin payı ~%11), kapı yok | **+2.99°** | **-3.12°** |
| EKF, ölçülen kovaryans + slip_gate | +0.11° | -0.25° |

- Kapı patinajı 0.1 sn içinde yakaladı; patinajsız çalıştırmada hiç tetiklenmedi (yanlış alarm 0 sn). Temel çizgi hatası
  (patinajsız) ~0.2°.
- Eşik seçimi aynı bag'de yapıldı; görülmemiş T4_1/T4_2 verisinde 106 sn'de 1 kısa epizot (~0.5 sn), en yüksek NIS 57.
  Zararsız: o süre tekerlek yok sayılır.
- Enjekte pencerenin yakalanan oranı: %35 patinaj %99, %15 patinaj %98, %10 patinaj %95 (tuning verisinde). %5 patinaj
  denenmedi; hesapla yakalanmaz (ortalama fark 0.025 rad/s, eşik 6 sigma = 0.049 rad/s).
- **Dürüst sınırlar:** patinaj sentetik (gerçek kayma değil). Jiroskop yalnız dönüşteki kaymayı görür; düz giderken iki
  tekerlek birlikte kayarsa (ileri hız hatası) göremez. `vx_factor` (10) tahmindir. Sahada kaygan yama ve sert kalkışla
  doğrulanacak (Faz D).
