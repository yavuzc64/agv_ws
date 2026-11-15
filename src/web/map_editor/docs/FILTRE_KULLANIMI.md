# Analiz kipi: filtre ve doğrulama kullanımı

**BLUF:** Analiz kipi (`N` tuşu) SLAM haritasını temizlemek ve her düzenlemeden sonra robotun erişimini doğrulamak içindir. Hiçbir adım haritayı kendiliğinden değiştirmez: her filtre önce **aday listesi** üretir, sen işaretleyip uygularsın, uygulama tek bir geri alınabilir işlemdir. Robot profili boşsa F3 ve erişilebilirlik raporu kapalıdır.

## İş akışı

1. **Profil (F1).** `nav2_params_file` parametresindeki dosya otomatik okunur; yoksa "Nav2 dosyası yükle…" ya da formla elle gir ve "Profili kaydet" (`maps/robot_profile.yaml`). Boş alan uydurulmaz. `T` aracı footprint'i imlecin altında haritayla aynı ölçekte çizer (içteki çember inscribed, dıştaki circumscribed).
2. **Baseline.** Harita yüklenince rapor otomatik hesaplanır; sonraki fark ve erişim kaybı bu yüklü revizyona göredir.
3. **F2 küçük iz silme.** Mavi = muhtemel mobilya ayağı (seçili değil, korunur), turuncu = insan izi, kırmızı = tekil nokta. `K` koruma fırçasıyla boyadığın alan hiç aday olmaz (Shift: sil).
4. **F3 duvar boşluğu.** Yalnız robotun geçemeyeceği darlıktaki boşluklar aday olur; kapılar olmaz. Elle için `W` sanal duvar: iki tık, uçlar duvara yapışır, kapı genişliğinde açıklık uyarılır, haritaya mı keepout bölgesine mi yazılacağı her seferinde sorulur (keepout için `purpose: keepout` katmanı gerekir).
5. **F4 dış sızıntı.** `S` ile iç alana tohum koy (yoksa en büyük boş bölge). İç alana bağlı olmayan boş bölgeler tek tek aday olur (toplu kabul yok). Aday çıkmıyorsa `O` ile "burası dış" noktası koy: iç alanla bağlıysa cyan **sızıntı yolu** kapatılmamış açıklığı gösterir. Sarı çizgiler unknown'a açık kenarlardır.
6. **F5 iç cep.** Oda ortasındaki küçük unknown lekeler boş yapılır; büyük veya duvar içi unknown aday olmaz.
7. **Rapor.** Kırmızı: ulaşılamayan bölge, erişim kaybı, çıkmaz sokak. Sarı: dar geçit, yüksek maliyet, duvar kaybı/yakını değişim. Katmanlar rapor kartındaki onay kutularıyla açılır (fark, costmap önizleme dahil).
8. **Kaydet.** Diyalog raporu gösterir. Kırmızı uyarı varsa onay kutusu zorunludur; onay `edits.json`'a yazılır. Etkinleştirirken kırmızı raporlu revizyon ayrıca uyarılır.

## Kayıt çıktısı

`revisions/rNNNN/edits.json`: ham PGM ve kayıtlı piksel sha256, profil, adım parametreleri, uygulanan filtre işlemleri (kabul/ret aday kimlikleri), rapor, `approved_red`. Sunucu yazılan haritayı yeniden okuyup her hücrenin trinary etiketini karşılaştırır; fark varsa kayıt reddedilir.

## Sınırlar

- Eşikler spesifikasyondaki başlangıç önerileridir; saha için kalibre et.
- Rapor tarayıcıda hesaplanır; sunucu yeniden hesaplamaz.
- Costmap önizlemesi yaklaşıktır, robottaki gerçek costmap'in yerine geçmez.
- Robot tarafı doğrulama (AMCL rosbag, Nav2 hedefleri) yapılmadı; bkz. `docs/map_editor_filters_agent.md` 7.2 ve `docs/DECISION_LOG.md` K21.
