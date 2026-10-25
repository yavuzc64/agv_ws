udp_teleop

BLUF: Başka bir bilgisayardan UDP ile elle sürüş; imzalı joystick paketlerini alıp /cmd_vel
yayınlar (eski robot_alici.py'nin ROS 2 karşılığı). Seri porta dokunmaz, hareketi
roboteq_driver uygular. Zincir sahte controller'la uçtan uca denendi, gerçek motorla denenmedi.

HIZLI BAŞLANGIÇ
  ros2 launch bringup manual_drive.launch.py                    # sürücü + teleop birlikte
  ros2 launch bringup manual_drive.launch.py normal_speed:=0.2  # hız tek yerden, launch'ta

ARAYÜZ
  UDP 5005        20 bayt gövde + 16 bayt HMAC-SHA256 (agvproto.py)   girdi
  /cmd_vel        geometry_msgs/Twist   çıktı, 50 Hz (boştayken sıfır)
  parametreler    bringup/config/udp_teleop.yaml
  Pozitif dönüş değeri sağa dönüştür (angular.z < 0).

TESTLER
  colcon test --packages-select udp_teleop && colcon test-result --verbose

KISITLAR
  Ortak anahtar ~/.agv_key (>=32 bayt, 600 izin) repoya girmez.
  İmzasız, eski seq'li ya da allow_ip dışı paket atılır; 0.25 sn paket yoksa çıkış sıfır.
  Kol önce nötrde görülmeden (silahlanma) komut yok sayılır.
  Başka cmd_vel kaynağı eklenince twist_mux gerekir; publish_idle_zero false yapılır.
  track_width roboteq_driver ile aynı tutulmalı.

AYRINTI
  docs/KULLANIM.md   protokol ve güvenlik, hız hesabı, launch hız argümanları, testler
