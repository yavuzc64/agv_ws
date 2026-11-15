map_editor

BLUF: Robotla aynı ağdaki bir tarayıcıdan SLAM haritalarını elle düzelten ve sıfırdan çizdiren
web editörü; ROS 2 düğümü sayfayı ve JSON API'yi sunar. Her kayıt yeni bir revizyon klasörü
olur, kaynak harita ve eski revizyonlar hiç silinmez. Durum: 1. aşama (çizim araçları, revizyon,
etkinleştirme); bölgeler ve çalışan Nav2'ye canlı yükleme 2. aşamada.

HIZLI BASLANGIC
  ros2 launch map_editor map_editor.launch.py            # http://<robot-ip>:8080
  ros2 launch map_editor map_editor.launch.py port:=8090 maps_dir:=~/agv_ws/maps

EN COK KULLANILAN CALISTIRMA KONFIGURASYONU
  Derleme:  cd ~/agv_ws && colcon build --symlink-install --packages-select map_editor
  Terminal 1 (robot PC):
    source /opt/ros/jazzy/setup.bash && source ~/agv_ws/install/setup.bash
    export ROS_DOMAIN_ID=42
    ros2 launch map_editor map_editor.launch.py
  Tarayıcı (aynı ağdaki PC): http://<robot-ip>:8080
    1. "İçe aktar": maps/ kökündeki eski haritayı (deneme_4.yaml) yeni klasöre KOPYALAR.
    2. Düzenle, "Kaydet" (not yaz) -> maps/<harita>/revisions/rNNNN/. Kaydete kadar her şey
       tarayıcıda kalır; 30 sn'de bir tarayıcıya taslak yazılır (sunucuya gitmez).
    3. "Etkinleştir" -> maps/<harita>/map.yaml bu revizyona işaret eder; Nav2 bunu okur.
  Motor ve sensör kullanılmaz; navigasyon açık olmak zorunda değil.

ARAYUZ
  HTTP :8080 /            web arayüzü (web/ klasörü, share/map_editor/web)
  HTTP /api/maps ...      JSON API; yollar map_editor/api.py başında
  maps/<id>/map.yaml      Nav2 map_server girdisi (etkin revizyona göreli image yolu)
  Parametreler (config/map_editor.yaml): maps_dir, bind_address, port, web_root
  ROS konusu/servisi yok (şimdilik).

KLASOR DUZENI (maps/<id>/)
  raw/              kaynak harita (bir kez yazılır)    active.yaml          etkin revizyon
  revisions/rNNNN/  map.pgm/.yaml, revision.yaml        activation_log.yaml  etkinleştirme geçmişi
                    (üst revizyon, not), operations.json (çizim işlemleri)

TESTLER
  colcon test --packages-select map_editor && colcon test-result --verbose
  Python çekirdek/API/HTTP birim testleri, düğüm testi (ROS_DOMAIN_ID 95, localhost),
  JS raster çekirdeği (node --test test/js; node yoksa atlanır) ve lint.

KISITLAR
  Yalnızca 8 bit PGM haritalar; origin yaw 0 varsayılır (değilse arayüz uyarır).
  Döndürme yalnız görünümdür (Hizala aracı, , ve . tuşları); harita ve map çerçevesi dönmez.
  En büyük harita 4000 x 4000 hücre. Kimlik doğrulama yok: ağa açık her tarayıcı yazabilir.
  Eski revizyondan yapılan kayıt "dal" olarak saklanır, birleştirme yok.
  Kural kapsamı: CONVENTIONS.md JS'i kapsamaz; JS'te de ASCII Türkçe yorum + fonksiyon
  başına tek cümle uygulandı. Karar: docs/DECISION_LOG.md K20.
