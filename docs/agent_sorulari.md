# Görev: Bitirme raporu Bölüm 4 (Experimental Results) ve 5 (Conclusion) için sistemi açıkla ve veri çıkar

Bu repo bir AGV'nin (iRob iCarry, diferansiyel sürüş, ROS 2 Jazzy) yazılımı. Raporu yazacak kişi repoyu göremiyor ve sistemin nasıl çalıştığını yalnızca senin açıklamandan ve verdiğin ham koddan öğrenecek.

## Kurallar
- Mevcut dosyaları değiştirme. Robota hareket komutu gönderme, stack başlatma, servis/action çağırma.
- Bag dosyalarını `ros2 bag play` ile OYNATMA (cmd_vel gerçek robota gidebilir). `rosbag2_py` ile yalnızca oku.
- Yazdığın analiz scriptleri ve çıktılar yalnızca yeni `ch4_pack/` klasörüne gitsin.
- Her bilgide `dosya:satır` ver. Tahmin etme; bulamadığına "bulunamadı" de.
- Üç şeyi ayır: KODDA GÖRÜLEN / LOG-BAG'DE ÖLÇÜLEN / SENİN ÇIKARIMIN.
- Her özellik için durum yaz: sahada çalışıyor (kanıtı) / kod var, kanıt yok / yalnızca plan.
- Şifre, token ve kamera görüntüsü ekleme.
- Ham kod istenen yerde özetleme ve "..." ile kısaltma yapma.

## 0. Genel
0.1 Bir teslimat görevini hedef girişinden başlangıca dönüşe kadar durum durum anlat (aynı kat ve farklı kat). Durum geçiş tablosu ver: durum, giriş koşulu, çıkış koşulu, timeout, hata dalı.
0.2 Çalışan node listesi, topic/service/action tablosu (tip, publisher, subscriber), TF tablosu.
0.3 `agv_manager`'ın durum makinesini içeren ham kodu ver.

## 1. Asansör süreci (EN KRİTİK)
1.1 Koridordan asansöre, kabine girişe, yeni katta çıkışa kadar her adımı sırayla anlat. Her adımda hareketi kim üretiyor (Nav2, PD, başka)?
1.2 Nav2'den PD'ye ve geri geçiş nasıl yapılıyor? Hangi node/lifecycle'lar duruyor veya uyutuluyor? Geçiş ne kadar sürüyor?
1.3 PD kontrol: girdi, hata tanımı (yanal, yön, mesafe), hedef ve referans çizgisi nasıl bulunuyor, denklemler, Kp/Kd değerleri, hız ve ivme limitleri, döngü frekansı, bitiş ve abort koşulları. Gain'ler nasıl seçildi?
1.4 Kapı açık/kapalı ve kapıdan geçiş nasıl algılanıyor? Lidar sektörü, eşikler, doğrulama süresi. Ara katta kapı açılırsa ne oluyor?
1.5 Ön odada/dar alanda Nav2 neden kullanılmadı? Kanıt göster (log hatası, abort, footprint/inflation değerleri, CPU ölçümü, commit mesajı).
1.6 Yardım isteme ve tablet onayları hangi mesajlarla yapılıyor?
1.7 Map switch: hangi servisler hangi sırayla çağrılıyor (map, keepout, speed mask), costmap temizleme, initial pose nereden geliyor, lokalizasyonun oturduğu nasıl doğrulanıyor?
1.8 Güvenlik: kabin ve kapıda PLC field mode hangisi? Collision monitor aktif mi?
1.9 HAM KOD: asansör durum makinesi, PD controller, kapı algılama, map switch, ilgili YAML ve launch dosyalarının tamamı.

## 2. Navigasyon
2.1 Tactile Direction Indicator (sarı şeritler) sorunu: takılma nasıl görülüyordu (titreşim, slip, replan, oscillation)? Çözüm için harita/costmap'te ne yapıldı (mask, filter, cost değeri, planner parametresi)? `git log`'dan eski ve yeni değerler, tarih. Global planner bu maliyeti gerçekten kullanıyor mu; kanıtla. HAM: planner, costmap ve mask YAML'ları.
2.2 Nav2'nin hangi modülleri kullanılıyor, hangileri kapalı veya yerine kendi node'unuz var? Her biri için gerekçe. Eski tam Nav2 config'i karşılaştırma için hâlâ çalıştırılabilir mi?
2.3 Local planner: dört hız adayı nedir? Corner-lock nedir? Global ve local footprint gerçek değerleri nedir? Local footprint gövdeden küçükse neden? HAM: controller kodu ve YAML.
2.4 Collision monitor çalışıyor mu? Gerçek cmd_vel zinciri ve twist_mux öncelikleri nedir (recovery monitor'den geçiyor mu)? Field mode isteğini hangi node gönderiyor?

## 3. Engel bekleme ve detour
3.1 Haritada olmayan engel nasıl tespit ediliyor? Bekleme süresi (8 s mi, parametre mi), sesli uyarı, sayaç ne zaman sıfırlanıyor?
3.2 Timeout sonrası: detour modülünün algoritması, yeni engeli costmap'e nasıl işliyor, yol uzunluğu kabul sınırı, başarısız olursa ne oluyor? 8 s'den uzun hareketsiz duran insan nasıl ele alınıyor?
3.3 Duvar ile engel nasıl ayırt ediliyor? Algoritma, eşikler, lokalizasyon hatasına tolerans, bilinen yanlış sınıflandırmalar. HAM KOD ve detour kodu.
3.4 İnsan yakınında yavaşlama var mı?

## 4. Recovery
4.1 Stuck tespiti: sinyaller, CUSUM parametreleri, sınıflar. "Path blocked" bir stuck class mı?
4.2 Denenmiş tüm manevralar, elenenler dahil. Her eleme için neden ve kanıt (commit, log, saha notu). Kanıt yoksa "kayıtlı kanıt yok" yaz.
4.3 Çift teker patinajı, tek teker patinajı ve engele fazla yaklaşma için hangi manevra sırası uygulanıyor, neden? Mevcut kayıtlarda her biri kaç kez denenmiş, kaç kez başarılı olmuş, ne kadar sürmüş?
4.4 HAM KOD: motion health, recovery manevraları, YAML.

## 5. Planlama (çok kat, çok hedef)
5.1 Hedefler nasıl kuyruğa alınıyor? Katlar ve aynı kattaki hedefler hangi kurala göre sıralanıyor (maliyet: Öklid, path uzunluğu, başka)? Asansör maliyeti hesaba katılıyor mu? Görev sırasında yeni hedef gelirse?
5.2 HAM KOD ve bir örnek: girdi hedef listesi ve çıkan sıra.

## 6. Ölçümler: mevcut bag ve loglardan HEMEN çıkar
6.1 Tüm bag/log/CSV dosyalarını listele: yol, tarih, süre, boyut, topic'ler, hangi senaryo (nasıl anladığını yaz).
6.2 Okuyup aşağıdaki CSV'leri `ch4_pack/data/` altına üret. Her satırda kaynak bag adı olsun. Zamanları mesaj zaman damgasından al; aşama sınırlarını hangi mesajdan belirlediğini yaz.
- `phases.csv`: run, aşama (normal sürüş, engel bekleme, detour, recovery, PD sürüş, kabine giriş, asansör bekleme, map switch, relocalization, kabinden çıkış), başlangıç, bitiş, süre
- `missions.csv`: run, hedef, başarı, toplam süre, yol uzunluğu, ortalama hız, replan sayısı
- `recovery.csv`: run, stuck class, manevra, sonuç, süre, yer değiştirme
- `pd.csv`: run, t, yanal hata, yön hatası, v_cmd, w_cmd, v_odom, w_odom
- `tactile.csv`: run, şeritten geçiş zamanı, hız, IMU ivme/yaw_rate RMS, wheel-gyro farkı
- `obstacle.csv`: run, tespit zamanı, bekleme, engel kalktı mı, detour başladı mı, ek yol, ek süre
6.3 Kapıdan geçiş için: kapıdan önce, geçiş anında ve sonra `/scan` noktaları (`x, y`, base_link ve map frame, zaman). Duvar/engel ayrımı için sınıf etiketli örnek scan'ler.
6.4 CPU/RAM/process verisi kayıtlarda var mı? Yoksa "tam Nav2" ile "sade stack" karşılaştırması için ölçüm scripti ve adımlarını yaz (çalıştırma, ben çalıştıracağım).
6.5 Hangi ölçümler kayıtlardan ÇIKMIYOR? Her biri için gereken yeni test: senaryo, tekrar sayısı, kaydedilecek topic'ler, komutlar.

## 7. Raporla uyum kontrolü
Kod ne diyor, tek tek cevapla: E-stop ve güç kesme hangi PLC'den geçiyor (Pizzato / Unitronics)? Hangi IMU kullanılıyor, magnetometer var mı? Adaptif EKF covariance yazıldı mı veya test edildi mi? Lokalizasyon AMCL mi? Tablet uygulaması mevcut mu?

## Çıktı
`ch4_pack.zip`:
- `OZET.md`: yukarıdaki 0-7 numaralarıyla cevaplar
- `code/`: istenen ham dosyalar, repo yapısı korunarak
- `config/`: YAML ve launch dosyaları
- `data/`: CSV'ler ve scan örnekleri
- `scripts/`: kullandığın analiz scriptleri
Büyük bag dosyalarını ekleme. Sonunda eksik kalanları ve emin olmadıklarını kısa listele.
