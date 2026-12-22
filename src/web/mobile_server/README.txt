mobile_server

BLUF: Tabletin robotla konuştuğu Node.js köprüsü; geliştirici arayüzünün (agv_console) kullanıcıya açık
işlemlerini aynı agv_manager servisleriyle yapar: çok katlı teslimat görevi (bir ya da çok hedef),
teslim onayı, iptal, yardım ve asansör onayı. Robotsuz ve sahte sunucuyla tablette denendi (K33);
gerçek robotta denenmedi.

HIZLI BASLANGIC
  npm install && npm test                 # ROS'suz; npm install bir kez
  npm run start:mock                      # sahte ROS, http://localhost:8095/api/v1/health
  npm run start:scenario                  # sahte ROS, iki kat; oda_102 uzun yolculuk, oda_401 asansör akışı

EN COK KULLANILAN CALISTIRMA KONFIGURASYONU
  Kurulum (bir kez; agv_nav_msgs mesajları npm install sırasında üretilir, ROS source'lu olmalı):
    cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install \
      --packages-up-to agv_nav_msgs mobile_server && source install/setup.bash
    cd src/web/mobile_server && npm install
    cd ~/agv_ws && colcon build --symlink-install --packages-select mobile_server --cmake-force-configure
  Mesaj tanımı (agv_nav_msgs) değişirse: cd src/web/mobile_server && npx generate-ros-messages
  Robot PC: autonomy.launch.py köprüyü yığın açıldıktan (manager BOOT'tan çıkınca) açar (kapatmak: mobile_server:=false). Tek başına (ayrı terminal):
    export ROS_DOMAIN_ID=42; source /opt/ros/jazzy/setup.bash; source ~/agv_ws/install/setup.bash
    ros2 launch mobile_server mobile_server.launch.py
  Tablet: adres <robot-ip>:8095. USB ile (Wi-Fi kapalı): bash tools/usb/install.sh; adres 127.0.0.1:8095.
  HAREKET: "görevi başlat" ve asansör onayı robotu SÜRER. Güvenli alan, e-stop elde; hız tavanı
  agv_manager ayarlarınındır (sahada otonom sürüş 0,40 m/s ile denendi).

ARAYUZ
  REST  GET  /api/v1/{health,status,maps,waypoints}
        POST /api/v1/mission/{start,stop,acknowledge,pickup,elevator_confirm,elevator_retry,
             elevator_unavailable}   (start gövdesi: {"waypoint_ids": ["<kimlik|oda no>", ...]};
             eski {"waypoint_id": "..."} tek hedef olarak çalışır)
  SSE   GET  /api/v1/events: snapshot, state, mission, waypoints, pose, battery, mission_result,
             pickup, media_config, prefetch, scene, cue
  Medya GET /api/v1/media/{config,files/<sha256>}   POST /api/v1/media/{enabled,preview}
  ROS istemci  /agv_manager/mission (SetMission: start, confirm), /agv_manager/cancel ve /acknowledge
               (Trigger), /agv_manager/elevator (ElevatorCommand: confirm, retry, switch)
  ROS abone    /agv_manager/state, /agv_manager/all_addresses (transient_local), /amcl_pose, /battery_state
  Parametreler config/mobile_server.yaml; launch: port, mock, config, media, voice

TESTLER
  npm test   (colcon test içinde de koşar; node_modules yoksa atlanır). ROS ve donanım gerekmez.

KISITLAR
  Her gönderim SetMission start'tır (tek hedef = tek duraklı görev); KARGOYU ALDIM = SetMission
  confirm; son onaydan sonra robot terminale döner (docs/API.md). Yalnız yayınlanmış paketlerin
  adreslerine (tüm katlar) gidilir; robot IDLE değilse ya da görev sürüyorsa start 409; en çok 30 durak.
  Asansörü manager seçer: tablet yalnız yardım (onay, tekrar dene, kullanılamıyor) ister. Kurtarma, bekletme, test modu, elle poz,
  joystick ve harita yenileme geliştirici arayüzünde kalır.
  Gerçek robotta kalan mesafe gösterilmez (agv_manager yayınlamıyor); distance_below yalnız mock'ta.
  Görev sonuçları ManagerState mission_phase geçişlerinden okunur (durak başına SUCCEEDED/ABORTED).
  Kimlik doğrulama yok (yalnız yerel ağ).

AYRINTI
  docs/API.md              tablet için istek/cevap ve hata kodları
  docs/MEDYA.md            medya, ses üretimi
  docs/USB_BAGLANTI.md     tableti USB ile bağlama
  docs/start_commands.txt  deneme komutları
  android_app/ENTEGRASYON.txt   tablet uygulaması (Java, Android 7)
