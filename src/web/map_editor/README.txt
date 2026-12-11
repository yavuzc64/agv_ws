map_editor

BLUF: Robotla aynı ağdaki bir tarayıcıdan SLAM haritalarını elle düzelten, sıfırdan çizdiren, bölge
katmanları (girilmez, güvenli, yavaş... anlamı serbest) ve isimli hedef/ara noktalar ekleten web
editörü; ROS 2 düğümü sayfayı ve JSON API'yi sunar. Her kayıt yeni bir revizyon klasörüdür, hiçbir şey silinmez.
Durum: bölgeler, Analiz kipi, çoklu harita (sekme, üst üste, kat hizalama), ölçüm, kırpma, noktalar
tamam; "Yayınla" navigasyon paketi (maps/nav) üretir, canlı yükleme yok.

HIZLI BASLANGIC
  ros2 launch map_editor map_editor.launch.py            # http://<robot-ip>:8080  (?perf: ölçüm)

EN COK KULLANILAN CALISTIRMA KONFIGURASYONU
  Derleme:  cd ~/agv_ws && colcon build --symlink-install --packages-select map_editor
  Robot PC: source ~/agv_ws/install/setup.bash && export ROS_DOMAIN_ID=42
            ros2 launch map_editor map_editor.launch.py
  Tarayıcı (aynı ağdaki PC): http://<robot-ip>:8080
    1. "İçe aktar": maps/ kökündeki eski haritayı yeni klasöre KOPYALAR.
    2. Hücreleri düzelt (B fırça, E silgi, L/R/P/G şekiller; ← → döndür, ↑ ↓ kalınlık).
    3. Bölge kipi: "+ Katman", sonra R/P ile çiz, V ile seç; W ile hedef/ara nokta ekle
       (sürükle: yön). Analiz kipi (N): F2-F5 filtreleri, erişilebilirlik raporu.
    4. Birden çok harita: listeden seçmek sekme açar; sahnedeki "Üst üste" çubuğundaki "Ayarlar"
       ayrı Çoklu harita panelini açar (hizalama; sol sürükle kaydırır, sağ sürükle döndürür);
       çubuktaki "İki haritaya da ekle" her kipte çizimi/bölgeyi/noktayı ikisine yazar. J, O: seç, ölç.
       Panelde "Hizalamayı haritaya uygula" hizayı referansın yeni revizyonuna kalıcı yazar.
       Tek harita için Q (Origin ve yön): haritayı dünyaya göre taşı/döndür, yeni revizyon yazar.
    5. "Kaydet" -> revisions/rNNNN/ (30 sn'de bir taslak). "Etkinleştir" -> Nav2'nin okuduğu
       maps/map_editor/maps/<harita>/map.yaml, masks/*.yaml ve waypoints.yaml bu revizyona geçer.
    6. Üst çubukta katı gir, "Yayınla": etkin revizyon maps/nav/ paketi ve building.yaml olur.
  Motor ve sensör kullanılmaz; navigasyon açık olmak zorunda değil.

ARAYUZ
  HTTP :8080 /            web arayüzü (web/, share/map_editor/web)
  HTTP /api/maps ...      JSON API (yollar map_editor/api.py başında); /api/profile robot/Nav2 profili
  maps/map_editor/maps/<id>/map.yaml        Nav2 map_server girdisi (etkin revizyon)
  maps/map_editor/maps/<id>/masks/*.yaml    bölge maskeleri (scale kipi, free 0 / occupied 1)
  maps/map_editor/maps/<id>/waypoints.yaml  etkin revizyonun noktaları (PoseStamped pose düzeni)
  Parametreler (config/map_editor.yaml): maps_dir, bind_address, port, web_root, nav2_params_file

TESTLER
  colcon test --packages-select map_editor && colcon test-result --verbose
  Python çekirdek/bölge/nokta/API/HTTP, düğüm testi (ROS_DOMAIN_ID 95, localhost), JS çekirdeği
  (node --test test/js; node yoksa atlanır) ve lint.

KISITLAR
  Yalnızca 8 bit PGM; origin yaw 0 varsayılır. Görünüm döndürme yalnız görünümdür. Kat hizalaması
  haritalara yazılmaz. En büyük harita 4000 x 4000 hücre. Kimlik doğrulama yok: ağa açık her
  tarayıcı yazabilir.

AYRINTI
  docs/KLASOR_DUZENI.md        revizyon klasörü ve maps/ düzeni
  docs/KULLANIM_NOKTALAR.md    hedef / ara nokta listesi ve waypoints.yaml biçimi
  docs/KULLANIM_COKLU_HARITA.md, docs/FILTRE_KULLANIMI.md
