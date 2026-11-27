# Görev: CustomNav v4 planını hazırla (kod yazma, önce plan)

Bu repoda (`/home/yavuz/agv_ws`, dal `CustomNav`) yeni bir plan (v4) hazırlamanı istiyorum. Önce kodu ve belgeleri incele, açık soruları bana sor, planı taslak olarak sun ve onayımı bekle. Onaydan önce kod yazma, dosya oluşturma, commit yapma.

## Okuman gerekenler

- `CLAUDE.md` ve oradan yönlendirilen kurallar: `ENVIRONMENT_RULES.md`, `CONVENTIONS.md`, `docs/hardware.md`, `docs/DECISION_LOG.md`.
- Mevcut plan v3: `docs/CustomNav/PLAN.md`. Faz 10–14 bitti; Faz 15 (ön oda kapısı) ve Faz 16 (kapanış) yapılmadı. v4 onaylanınca v3 `archive/` altına taşınır.
- Tasarım: `docs/CustomNav/local_planner_design.md`; arayüz sözleşmesi: `src/navigation/navigation/docs/ARAYUZ.md`; saha testleri: `docs/CustomNav/SAHA_TESTLERI.md`.
- PLC sürücüsü: `src/hardware/plc_driver/` (şu an yalnızca bobin yazıyor, Modbus işlev kodu 05).

## Kapsam

- **Bu planın konusu:** tek katta çalışmak ve hedefe gitmek.
- **Kapsam dışı (planda yalnızca "sonra" diye geçsin):**
  - asansör durum makinesi,
  - kat ve harita değiştirme,
  - navigasyon sırasında SLAM ile harita güncelleme.
- **Yine de unutma:** Bina çok katlı olacak ve her katın ayrı haritası olacak. Bu planda tasarlanan veri yapıları (harita kimliği, adresler, bölgeler) ileride kat bilgisini taşıyabilecek şekilde kurulmalı, ama çok katlı çalışma bu planda uygulanmayacak.

## Ön koşul

Harita editörünün bulunduğu başka bir dalı bu dala ben merge edeceğim. Merge'ü sen yapma. Plan, merge sonrası durumu esas alsın.

Merge bitmediyse editörün veri biçimlerini tahmin etme. Biçime bağlı kısımları "merge sonrası netleşecek" diye işaretle.

Kat haritalarını ben çıkardım ama şu an bu dalda yok, merge ile ya da ayrıca gelecek.

## Fazlar (öncelik sırasıyla)

### 1. Harita entegrasyonu: tek kaynak

**Editörün yaptıkları:**
- haritayı düzenlemek,
- yavaşlama, keepout ve yasak bölgeleri koymak,
- adres ve ara yol pozlarını işaretlemek.

**İstenen:** Haritalar ve editör çıktıları tek bir yerde dursun. Sistem her şeyi oradan çeksin ve dağıtsın:
- harita sunucusu,
- keepout ve hız filtreleri (maskeler),
- manager'ın adres tablosu,
- geçit bölgeleri (Faz 3),
- hız bölgeleri (Faz 4).

Editör yazar, navigasyon yalnızca okur; aynı verinin iki kopyası olmamalı.

**Planda net olması gerekenler:**
- Hangi dizin ve dosya biçimi kullanılacak?
- Launch dosyaları ve manager doğru haritayı nereden seçecek (tek parametre)?
- Bir harita güncellenince ne yeniden yüklenecek?

Şu an haritalar `maps/` altında ve git dışında; `navigation.launch.py` varsayılanı `deneme_4.yaml`. Haritaların git'e girip girmeyeceğini bana sor.

**Adresler:** Ileride kullanıcılar robot üzerindeki tabletten oda adresi girecek. Bu adresler bizim haritada poz olarak işaretlediğimiz yerler. Manager'a "adrese git" girişi bu faz ya da Faz 5 içinde tasarlansın. Tablet ve bizim arayüzümüz aynı girişi kullanabilmeli.

### 2. Küçük düzeltmeler

- **Kaçınmada yol görünmüyor:** Kaçınma manevrası sahada çalıştı. Ama RViz'de global yol değişmedi, ben de robotun bu hâlde nasıl ilerlediğini anlayamadım. Sebebi şu: dolaşma yolu ayrı planlayıcıdan (`/detour/detour_planner`) geliyor, manager onu doğrudan `follow_path`'e veriyor; RViz ise yalnızca `/plan`'ı gösteriyor.
  - İstenen: o anda izlenen yol, kaynağı ne olursa olsun tek bir topic'te yayınlansın.
  - RViz yapılandırması (`bringup/rviz/customnav_remote.rviz`) buna göre güncellensin.
- **A\* yolu çok köşeli görünüyor:** NavFn, `use_astar: true` ile çalışıyor. Bu yorumu yalnızca RViz'e bakarak yaptım; sürüşü etkileyip etkilemediğini bilmiyorum.
  - Önce etkiyi ölç: pivot sayısı, yön hatası, hız düşüşü. Bunun için bir sürüş kaydını (bag) kullan ya da benden kayıt iste.
  - Gerekirse yumuşatıcı (smoother) ya da düz çizgili bir planlayıcı (ör. Theta\*) öner.

### 3. Düz geçiş manevrası, lidarla ortalama (ön oda kapısı; v3 Faz 15'in yerine geçer)

**Sorun:** Asansörün kapısının bulunduğu yerde yaklaşık 3 m² bir ön oda var. Bu odanın asansör kapısından ayrı, 90 cm genişliğinde bir kapısı daha var. Global costmap'teki şişirme (inflation) yüzünden robot bu kapıdan geçemiyor.

**İstenen manevra:**
- Haritada işaretlenen iki poz (A ve B) arasında düz gidilir.
- Yanal sapma, lidarla görülen iki yan engelin (kapı kasası, duvarlar) ortasına göre bir PD (gerekirse PID) kontrolcüyle düzeltilir.
- Global planlayıcı yalnızca A'ya kadar ve B'den sonrası için kullanılır.
- A'da yön B'ye çevrilir. A→B arasında pivot yok, hız düşük, kaçınma (dolaşma) kapalı.
- A ve B pozlarını haritada ben işaretleyebiliyorum; bölge Faz 1'deki editör verisiyle tanımlanacak.

**Neden şimdi:** Bu manevranın aynısı ileride asansör önüne girişte de kullanılacak. Asansör senaryosu kabaca şöyle: lidarla ortalayarak iki nokta arası düz gidilir, kabine girince pivot yapılır, kapının açılması beklenir. Asansör durum makinesi sonra yapılacak, ama düz geçiş manevrası şimdi yeniden kullanılabilir bir yapı taşı olarak yazılsın.

**Düşünmeni istediğim noktalar:**
- **Ortalama:** Lidar taramasından sol ve sağ uzaklık nasıl çıkarılacak (pencere açıları, en az nokta sayısı)?
- **Tek taraf ya da hiç yan görünmezse:** Kapı kasası kısa olabilir, oda açık olabilir. Bu durumda harita ve AMCL'ye göre düz yol takibine geçiş ya da ikisinin harmanlanması nasıl olacak?
- **Düzeltme sınırları:** Düzeltmenin üst sınırı ne olacak? İleri hız ortalama hatasına göre nasıl düşürülecek?
- **Mimari:** Manevra hangi pakete yerleşecek? Mevcut `ElevatorApproach` profili (`agv_local_planner`: pivotsuz, hassas) temel alınabilir mi, yoksa ayrı bir kontrolcü mü gerekli?
- **Durdurma:** Collision monitor ile ilişkisi ve hangi koşulda manevranın iptal edileceği.
- **Ayak izi:** v3 Faz 15'teki ayak izi küçültmesini uygulama.
  - `robot.yaml`'a göre gövde 0.60 (boy) × 0.65 m (en).
  - "Gövde + 2.5 cm" eni zaten 0.70 yapar, yani geçişte en yönünde kazanç yok.
  - Asıl çözüm, kapıda global planlayıcıyı devre dışı bırakan bu manevra.
- **Yan pay:** Collision monitor yan payı 0.05 m ise 0.65 + 0.10 = 0.75 m eder. Bu, 0.90 m'lik kapıda yanlarda 7.5'er cm bırakır. Yeterli mi, değerlendir.
- **Hedef ön odadaysa:** B'den hedefe 3 m²'lik odada plan yapılabiliyor mu, kontrol et.

**Testler:** ortalama hesabı (sentetik taramalar), kontrolcü, bölge yükleme, görevin A / A→B / B sonrası olarak parçalanması.

### 4. Hokuyo alan modları (PLC üzerinden) ve düz yolda hız artışı

**PLC tarafı:** Hokuyo'da farklı hızlarda çarpma durumları için 3 alan seti var. Işıkları sürdüğümüz PLC, Modbus TCP ile 192.168.1.20:502 adresinde. Bu PLC'de **holding register 0** değiştirilince Hokuyo modu doğrudan değişiyor.

**Modlar:**
1. **Pivot modu:** Robot kendi etrafında dönerken kullanılır. Collision monitor da payları kısar (mevcut `pivot_uses_recovery_body`) ve PLC güvenlik alanını kapatır.
2. **Normal mod:** Yaklaşık 30 cm'lik alan, yavaş sürüş. Şu anki davranış bu.
3. **Geniş mod:** İleride hız bölgelerinde düz giderken kullanılacak.

**İstenen:** Mod, robotun manevrasına ve hızına göre otomatik seçilsin. Hız bölgeleri editörden gelir (Faz 1).

**Planda olması gerekenler:**
- **PLC sürücüsü:** `plc_driver` Write Single Register (işlev kodu 06) yazabilsin. PLC izin veriyorsa Read Holding Registers (03) ile geri okunarak doğrulansın.
- **Seçimin ROS arayüzü:** topic mi, servis mi? Kim karar veriyor? Manager tek karar noktası, ama pivotu local planner'ın takip durum makinesi (FSM) başlatıyor. Mod değişimi pivottan önce olmalı; local planner pivota başlamadan modun değiştiğini nasıl bilecek, bunu tasarla.
- **Sıralama kuralları:**
  - Hızlanmadan önce geniş moda geçilir, alan küçülmeden önce hız düşürülür.
  - Pivot modu yalnızca doğrusal hız ~0 iken açılır, doğrusal harekete geçmeden önce kapanır.
- **Hız sınırı:** Her modun bir hız tavanı olsun ve yazılımda (ör. collision monitor) etkin moda göre uygulansın.
- **Güvenlik:** Pivot modunda PLC güvenlik alanı kapalı olduğu için tek koruma yazılımdaki collision monitor oluyor; Hokuyo da güvenlik sınıfı sensör sayılmıyor. Bu riski planda açıkça yaz. Önlem öner: pivot modu için zaman aşımı, otomatik geri dönüş, PLC tarafında zaman aşımı olup olmadığı.
- **Hata durumu:** PLC'ye ulaşılamaz ya da geri okuma tutmazsa en kısıtlayıcı güvenli davranışa geç. Bu durumda geniş mod ve yüksek hız kullanılmaz; pivot modunun ne olacağını tasarla.
- **Arayüz:** Etkin mod ve geçiş nedeni manager durumunda ve arayüzde (Faz 5) görünsün.
- **Hız artışı:** Düz yolda hız artışı bu fazın sonucu olacak. Şu an otonom hız 0.40 m/s, donanım azami hızı 1.5 m/s.

**Bilmediklerimiz (bana sor, tahmin etme, parametre yap):**
- register 0'da her modun sayısal değeri,
- PLC'nin etkin modu geri bildirip bildirmediği,
- heartbeat kesilince PLC'nin modu değiştirip değiştirmediği,
- her alanın boyutu ve şekli,
- her modun hız tavanı,
- mod geçişinin Hokuyo'da ne kadar sürdüğü,
- geniş modda hedeflenen hız.

### 5. Manager izleme ve kontrol arayüzü

**Kimin için:** Yalnızca bizim (geliştiricilerin) robotu izleyip kontrol etmemiz için. Admin/operatör ayrımı yok. Son kullanıcı tableti ayrı bir konu.

**Teknoloji:** Seçim açık. Seçenekler:
- web: editörde zaten HTML kodu ve web sunucusu var; manager için ayrı bir web sunucusu kurulabilir,
- rqt: topic'leri dinleyen ve içinde RViz benzeri bir bölüm olan arayüz (oradan gerektiğinde ilk poz verilir).

Robot bilgisayarı Cincoze (ros-base, ekransız, 8 GB RAM); arayüz ağdaki başka bir makineden kullanılacak. Seçenekleri artı/eksi ve robot CPU yüküyle karşılaştır, bir öneri yap, seçimi bana bırak.

**İstenenler:**
- **Harita görünümü:**
  - 2D Pose Estimate (ilk poz),
  - adrese hedef gönderme,
  - haritada serbest hedef verme,
  - robotun konumu,
  - izlenen yol.
- **Katmanları hissettirme:** keepout, yasak ve yavaşlama bölgeleri, hız bölgeleri, adresler, geçit bölgeleri. Etkin harita kimliği ve katı görünür olsun. Katman açıp kapatma olabilir.
- **Manager durumu:**
  - anlık durum (state),
  - son durum değişikliğinin nedeni,
  - manager'ın verdiği kararlar (akan bir liste),
  - etkin Hokuyo modu.
- **Recovery aksiyonları:**
  - doğrudan tetiklenip çalıştırılabilsin,
  - sensör verisiyle tamamlanan aksiyonlar ayarlanabilir bir zaman aşımıyla çalışsın.
- **Son 3 recovery:** neden, saat ve konum (harita kimliği, koordinat) ile listelensin.
- **Önerilecek geliştirmeler:** Ne eklenebilir, araştır ve öner. Örnekler: e-stop ve PLC bağlantı durumu, hız, lidar taraması, lokalizasyon sağlığı, görev geçmişi, log indirme. Hangilerinin yapılacağını ben seçeceğim.

Manager'da arayüz için eksik olan topic veya servisler (karar günlüğü, recovery tetikleme, recovery geçmişi) bu fazda tasarlanıp `ARAYUZ.md`'ye eklensin.

### 6. Kapanış

- README'ler, `ARAYUZ.md`, `DECISION_LOG.md` (yeni kararlar), `SAHA_TESTLERI.md` (her fazın saha maddesi), `CLAUDE.md` "Current state", lint.
- v3'ten kalan saha maddeleri (SAHA 1.7, 1.8, 1.9, 3B, 3C) de listede kalsın.

### Sonraya kalanlar (planda yalnızca başlık olarak)

- asansör durum makinesi ve kabinde harita değiştirme,
- çok katlı çalışma,
- navigasyon sırasında SLAM ile harita güncelleme: bina düzeni değişince kontrollü başlatılan, operatörsüz yapılan, eski haritayla gezerken yeni haritayı oluşturan bir süreç.

## Çalışma biçimi

- **Plan:** Her faz için dokunulacak paketler, yapılacaklar, testler, saha maddesi ve bana sorulacakları yaz. v3'teki biçimi örnek al. Taslağı sohbette sun; onaydan sonra `docs/CustomNav/PLAN.md`'ye yaz.
- **Uygulama:** Her faz bitince özet ver. Commit'i yalnızca ben söyleyince yap.
- **Donanım değerleri:** Tahmin etme. Belgede yoksa parametre yap ve bana sor.
- **Gerçek robot:** Motor çalıştırmadan ya da PLC'ye (gerçek donanım) yazmadan önce bana sor; hız, süre ve e-stop hazırlığını belirt.
- **Testler:** localhost'ta, gerçek robottan farklı bir `ROS_DOMAIN_ID` ile. Yeni test için kullanılmayan bir domain seç; 42 gerçek robot, 91 ve 92 başka testlerde dolu.
- **Bekleme:** 15 dakikadan uzun sürecek bir işe başlamadan önce haber ver.
