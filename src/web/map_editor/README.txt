map_editor

BLUF: Robotla aynı ağdaki bir tarayıcıdan SLAM haritalarını elle düzelten, sıfırdan çizdiren ve
haritaya bölge katmanları (girilmez, güvenli, yavaş... anlamı serbest) ekleten web editörü; ROS 2
düğümü sayfayı ve JSON API'yi sunar. Her kayıt yeni bir revizyon klasörüdür, hiçbir şey silinmez.
Durum: 2. aşama + Analiz kipi + çoklu harita (sekmeler, üst üste, kat hizalama), seçim-dönüşüm, ölçüm,
tuval kırpma; bölgeler Nav2'ye bağlanmadı, canlı yükleme yok.

HIZLI BASLANGIC
  ros2 launch map_editor map_editor.launch.py            # http://<robot-ip>:8080  (?perf: ölçüm)

EN COK KULLANILAN CALISTIRMA KONFIGURASYONU
  Derleme:  cd ~/agv_ws && colcon build --symlink-install --packages-select map_editor
  Terminal 1 (robot PC): source ~/agv_ws/install/setup.bash && export ROS_DOMAIN_ID=42
    ros2 launch map_editor map_editor.launch.py
  Tarayıcı (aynı ağdaki PC): http://<robot-ip>:8080
    1. "İçe aktar": maps/ kökündeki eski haritayı yeni klasöre KOPYALAR.
    2. Hücreleri düzelt (B fırça, E silgi, L/R/P/G şekiller; A hizala, ← → döndür, ↑ ↓ kalınlık).
    3. Bölgeler: sağ panel "+ Katman" (şablon, ad, renk, maske 0-100, özellikler), sonra
       Bölge kipinde (M ya da araç çubuğundaki Böl) R dikdörtgen / P çokgen ile çiz, V ile seç/taşı/köşe düzenle.
    4. "Kaydet" -> revisions/rNNNN/. Kaydete kadar her şey tarayıcıda; 30 sn'de bir taslak.
    5. "Etkinleştir" -> maps/map_editor/maps/<harita>/map.yaml ve masks/*.yaml bu revizyona işaret eder.
    6. Analiz kipi (N): robot profili, F2-F5 aday filtreleri, erişilebilirlik raporu; Kaydet
       raporu gösterir, kırmızı uyarı onay ister. Ayrıntı: docs/FILTRE_KULLANIMI.md
    7. Birden çok harita: listeden seçmek yeni sekme açar; sağ panel "Üst üste" ile iki kat
       üst üste hizalanır/karşılaştırılır; J seç ve dönüştür, O ölç. Ayrıntı: docs/KULLANIM_COKLU_HARITA.md
  Motor ve sensör kullanılmaz; navigasyon açık olmak zorunda değil.

ARAYUZ
  HTTP :8080 /            web arayüzü (web/, share/map_editor/web)
  HTTP /api/maps ...      JSON API; yollar map_editor/api.py başında
  maps/map_editor/maps/<id>/map.yaml   Nav2 map_server girdisi (etkin revizyon)
  HTTP /api/profile ...   robot/Nav2 profili (maps/map_editor/config/robot_profile.yaml);
                          nav2_params_file parametresi
  maps/map_editor/maps/<id>/masks/<katman>.yaml, index.yaml
                          bölge maskeleri: scale kipi, free 0 / occupied 1; bölge içi = maske
                          değeri, dışı 0. index.yaml katman özelliklerini taşır.
  Parametreler (config/map_editor.yaml): maps_dir, bind_address, port, web_root, nav2_params_file

KLASOR DUZENI (maps/ altinda editorun TEK klasoru: maps/map_editor/; kokte yeni dosya acilmaz)
  maps/*.yaml/.pgm         eski haritalar, yalniz "Ice aktar" kaynagi (okunur, degismez)
  maps/map_editor/config/  haritalar arasi ayarlar (robot_profile.yaml, alignments.yaml)
  maps/map_editor/maps/<id>/ harita depolari, ayrintisi asagida
  Eski duzende kokte duran <id>/ klasorleri ve robot_profile.yaml ilk acilista buraya
  tasinir (rename, silme yok). Yeni dosya turu icin map_editor/ altinda alt klasor acilir.
  maps/map_editor/maps/<id>/
  raw/              kaynak harita (bir kez yazılır)    active.yaml, activation_log.yaml
  revisions/rNNNN/  map.pgm/.yaml, revision.yaml, operations.json,
                    zones.yaml (map çerçevesi, metre), masks/<katman>.pgm/.yaml,
                    edits.json (filtre işlemleri, rapor, onay, PGM sha256)

TESTLER
  colcon test --packages-select map_editor && colcon test-result --verbose
  Python çekirdek/bölge/API/HTTP, düğüm testi (ROS_DOMAIN_ID 95, localhost), JS çekirdeği
  (node --test test/js; node yoksa atlanır) ve lint.

KISITLAR
  Yalnızca 8 bit PGM; origin yaw 0 varsayılır. Görünüm döndürme yalnız görünümdür; seçimin
  döndürülmesi hücreleri değiştirir (Seç ve dönüştür). Kat hizalaması haritalara yazılmaz.
  En büyük harita 4000 x 4000 hücre. Kimlik doğrulama yok: ağa açık her tarayıcı yazabilir.
  Eski revizyondan kayıt "dal" olarak saklanır, birleştirme yok.
  CONVENTIONS.md JS'i kapsamaz; JS'te de ASCII Türkçe yorum uygulandı. Karar: DECISION_LOG K20.
  Analiz raporu tarayıcıda hesaplanır; sunucu yeniden hesaplamaz, yalnız onay ve round-trip denetler.
  F6/F7 analizi "bilinen alan + 2 m" penceresinde hesaplanır (4000x4000 haritada süre için); büyük haritada
  süre bilinen hücre sayısıyla doğrusal artar (ayrıntı: docs/KULLANIM_COKLU_HARITA.md, DECISION_LOG K22).

AYRINTI
  docs/FILTRE_KULLANIMI.md           Analiz kipi: adımlar, araçlar, rapor, kayıt kapısı
  docs/KULLANIM_COKLU_HARITA.md      sekmeler, üst üste, kat hizalama, seçim-dönüşüm, ölçüm, tuval
  docs/map_editor_filters_agent.md   özelliklerin kaynak spesifikasyonu (F1-F7)
