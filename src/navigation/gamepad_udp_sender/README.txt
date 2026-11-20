gamepad_udp_sender

BLUF: Robota Bluetooth ile bağlı PS4 kolunu (DualShock 4) okuyup udp_teleop'a imzalı UDP paketi
gönderir; laptop_gonderici.py'nin robotta çalışan karşılığıdır, kontroller aynıdır. Işık çubuğu
sürüş durumunu, haritalama oturumunda haritalama durumunu da gösterir. Kol koparsa ya da 0.2 sn veri
gelmezse: hold_on_link_loss=0 sürüşü kapatır; 1 (bringup yaml'ı) sürüşü açık tutar, sıfır hız yollar, kol dönünce çubuk nötrken devam eder.

HIZLI BAŞLANGIÇ
  ros2 launch bringup manual_drive.launch.py gamepad:=true    # sürücü + teleop + bu node
  R1 = sürüşü aç/kapat (her zaman KAPALI başlar), Options = kapat
  Sol çubuk Y = ileri/geri, sağ çubuk X = dönüş, L2 basılı = turbo
  Kare = haritalamayı duraklat, yuvarlak = devam et (yalnız haritalama oturumunda)
  Işık (sürüş profili): kırmızı = kapalı, yeşil = açık, mor = turbo
  Işık (haritalama profili): kırmızı = sürüş kapalı; sürüş açıkken turkuaz nefes = haritalıyor,
    kehribar sabit = duraklatıldı, macenta yanıp sönme = durum bilinmiyor, hızlı yanıp sönme =
    istek cevabı bekleniyor. Titreşim: kısa = tamam, uzun = istek başarısız

EN ÇOK KULLANILAN ÇALIŞTIRMA KONFİGÜRASYONU
  Derleme: cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install \
    --packages-select gamepad_udp_sender bringup
  Robot terminali: export ROS_DOMAIN_ID=42; source ~/agv_ws/install/setup.bash
  Elle sürüş: ros2 launch bringup manual_drive.launch.py gamepad:=true (motor sürer: e-stop elde)
  Haritalama profili (kare/yuvarlak): köprü artık `mapping` paketindeki mapping_pause (localization slam:=true ile açılır); kılavuz docs/HARITALAMA_KILAVUZU.md.

ARAYÜZ
  /dev/input/event*    evdev               girdi; kol ve hareket sensörü, ada ve MAC'e göre bulunur
  UDP 127.0.0.1:5005   agvproto            çıktı, 50 Hz; paket biçimi udp_teleop.agvproto'dan
  /mapping/state       std_msgs/String     girdi: mapping|paused|unknown; ilk mesaj profili açar
  /mapping/set_paused  std_srvs/SetBool    istemci; kare true, yuvarlak false (call_async, 2 sn)
  parametreler         bringup/config/gamepad_udp_sender.yaml

TESTLER
  colcon test --packages-select gamepad_udp_sender && colcon test-result --verbose
  test/unit (ROS'suz, lint, ışık ve tuş mantığı) ve test/node (kol yokken durdurma paketleri,
  haritalama durumunun okunması) var.

KISITLAR
  hold_on_link_loss=1 donanımda denenmedi (yalnız birim testi); R1/Options sürüşü yine kapatır.
  Kullanıcı input grubunda olmalı; ışık için ~/config/99-agv-devices.rules kuralı yüklü olmalı.
  Kol eşleme: bluetoothctl ile pair + trust; sonra PS tuşu kolu kendisi bağlar.
  gamepad:=true iken udp_teleop yalnızca 127.0.0.1'i dinler; laptop göndericisi yok sayılır.
  Tuş/eksen adları DS4 (hid-playstation) içindir; başka kolda yaml'dan değişir. Kare/yuvarlak
  adları (BTN_WEST/BTN_EAST) donanımda evtest ile henüz doğrulanmadı.
  Işık her değişimde bir Bluetooth raporu gönderir; light_rate (20 Hz) bu yüzden sınırlıdır.
