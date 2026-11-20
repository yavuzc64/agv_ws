mapping

BLUF: slam_toolbox ile elle haritalama yardımcıları: kare/yuvarlak duraklat-devam köprüsü (mapping_pause), haritayı bugünün tarihli klasörüne aralıklı kaydeden düğüm (map_autosave) ve eski bir kayıttan aynı haritaya devam ettiren düğüm (map_resume). Durum: birim testli ve map_autosave sahte /map ile denendi; gerçek slam_toolbox ve robotla denenmedi.

HIZLI BAŞLANGIÇ
  ros2 launch bringup full_stack.launch.py localization:=true normal_speed:=0.30 boost_factor:=1.0
  ros2 launch bringup full_stack.launch.py localization:=true resume:=latest      # eski kayıttan devam
  ros2 service call /mapping/save std_srvs/srv/Trigger                            # elle kayıt
  ros2 service call /mapping/set_paused std_srvs/srv/SetBool "{data: true}"       # kolsuz duraklat

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Adım adım akış: docs/HARITALAMA_KILAVUZU.md (kol tuşları, ışıklar, kayıt, devam). Motor sürülür:
  e-stop elde, 0.30 m/s, turbo kapalı. Üç düğüm localization.launch.py slam:=true ile açılır.

ARAYÜZ
  mapping_pause   /mapping/set_paused (SetBool), /mapping/state (mapping|paused|unknown); slam_toolbox pause toggle'ını idempotent yapar
  map_autosave    /map girdi; /mapping/save (Trigger); maps/YYYY-MM-DD/map_HHMMSS.{pgm,yaml,posegraph,data}
                  parametreler output_root (~/agv_ws/maps), save_interval (60 s), save_posegraph (true)
  map_resume      /initialpose girdi (RViz 2D Pose Estimate); slam_toolbox/deserialize_map START_AT_GIVEN_POSE
                  parametreler posegraph (latest veya uzantısız yol), output_root

TESTLER
  colcon test --packages-select mapping   (ROS'suz birim testleri + lint)

KISITLAR
  Kare/yuvarlak tuş adları (gamepad_udp_sender) donanımda doğrulanmadı. Aralıklı kayıt değişmeyen haritayı
  yazmaz. Pose graph yazımı çöküşle yarım kalabilirse resume için önceki kaydı ver. Yükleme oturumda bir kez.

AYRINTI
  docs/HARITALAMA_KILAVUZU.md   kullanım kılavuzu (paket dışında, proje docs'unda)
