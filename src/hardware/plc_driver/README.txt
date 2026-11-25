plc_driver

BLUF: PLC'nin ana ışık (kırmızı/yeşil/mavi), buzzer ve heartbeat çıkışlarını Modbus TCP ile ROS
konularından sürer; eski plc_modbus_test.py'nin yerine geçer. manual_drive.launch.py ile başlar,
PLC'ye ulaşılamazsa yalnızca uyarı verir ve sürüşü etkilemez. pymodbus gerekmez (kendi istemcisi var).

HIZLI BAŞLANGIÇ
  ros2 launch bringup manual_drive.launch.py            # plc:=false ile kapatılır
  ros2 topic pub --once /plc/light std_msgs/msg/String "{data: red}"
  ros2 topic pub --once /plc/light std_msgs/msg/String "{data: 'off'}"   # off tırnaklı olmalı (YAML false okur)

ARAYÜZ
  plc/light    std_msgs/String   giriş: red, green, blue, white (üçü), off; '+' ile birleşir (red+green)
  plc/buzzer   std_msgs/Bool     giriş: True = buzzer'a izin (yalnızca enable_buzzer: true iken yazılır)
                                      kesintisiz ötmez: 3 s çalar, 7 s susar (buzzer_on/off_time)
  plc/field_mode        String   giriş: pivot, normal, wide (Hokuyo alan modu; register 0: 2, 0, 1)
  plc/field_mode_state  String   çıkış (transient_local): normal, wide, pivot, switching, fault:<neden>
  Modbus TCP   192.168.1.20:502  bobin 0 kırmızı, 1 yeşil, 2 mavi, 3 buzzer, 4 heartbeat
  parametreler bringup/config/plc.yaml

TESTLER
  colcon test --packages-select plc_driver && colcon test-result --verbose
  test/unit ROS'suzdur (sahte Modbus sunucusu, lint dahil); donanım testi yoktur.

KISITLAR
  Çıkışlar 10 Hz'de her döngüde yeniden yazılır; düğüm kapanınca ışıklar ve heartbeat 0 olur.
  Buzzer yazımı eski betikte yorum satırıydı, bu yüzden varsayılan kapalı.
  unit_id 1 ve açılış rengi (green) tahmindir; gerçek PLC'de unit_id 1 kabul edildi.
  Eski betik pymodbus'un varsayılan birim numarasına dayanıyordu.
  Komut gelmezse son ışık korunur; zaman aşımı yoktur.
  Alan modu yalnız değişince yazılır, geçiş süresinden (1 s) sonra geri okunur; uymazsa fault.
  Pivot istegi 5 s yenilenmezse sürücü normale döner (PLC'nin kendi zaman aşımı bilinmiyor).
  Açılış ve kapanışta normal (0) yazılır. Pivot modunda PLC güvenlik alanı kapalıdır.
