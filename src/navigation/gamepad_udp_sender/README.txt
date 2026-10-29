gamepad_udp_sender

BLUF: Robota Bluetooth ile bağlı PS4 kolunu (DualShock 4) okuyup udp_teleop'a imzalı UDP paketi
gönderir; laptop_gonderici.py'nin robotta çalışan karşılığıdır, kontroller aynıdır. Işık çubuğu
sürüş durumunu gösterir. Kol koparsa ya da 0.2 sn veri gelmezse sürüş kapanır.

HIZLI BAŞLANGIÇ
  ros2 launch bringup manual_drive.launch.py gamepad:=true    # sürücü + teleop + bu node
  R1 = sürüşü aç/kapat (her zaman KAPALI başlar), Options = kapat
  Sol çubuk Y = ileri/geri, sağ çubuk X = dönüş, L2 basılı = turbo
  Işık: kırmızı = kapalı, yeşil = açık, mor = turbo; açılıp kapanırken kısa titreşim

ARAYÜZ
  /dev/input/event*   evdev       girdi; kol ve hareket sensörü, ada ve MAC adresine göre bulunur
  UDP 127.0.0.1:5005  agvproto    çıktı, 50 Hz; paket biçimi udp_teleop.agvproto'dan
  parametreler        bringup/config/gamepad_udp_sender.yaml

TESTLER
  colcon test --packages-select gamepad_udp_sender && colcon test-result --verbose
  test/unit (ROS'suz, lint dahil) ve test/node (kol yokken durdurma paketleri) var.

KISITLAR
  Kullanıcı input grubunda olmalı; ışık için ~/config/99-agv-devices.rules kuralı yüklü olmalı.
  Kol eşleme: bluetoothctl ile pair + trust; sonra PS tuşu kolu kendisi bağlar.
  gamepad:=true iken udp_teleop yalnızca 127.0.0.1'i dinler; laptop göndericisi yok sayılır.
  Tuş/eksen adları DS4 (hid-playstation) içindir; başka kolda yaml'dan değişir.
