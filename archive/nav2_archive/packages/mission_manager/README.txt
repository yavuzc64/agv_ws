mission_manager

BLUF: Çok katlı teslimatın görev katmanı olacak: görev durum makinesi, bina modeli (kat, adres,
asansör çapaları), asansör alt makinesi, ışık/buzzer sinyal yöneticisi ve operatör konsolu.
Durum: yalnız iskelet. Durum ve olay enum'ları, veri sınıfları var; mantık TODO(yavuz) ve
NotImplementedError. Henüz çalıştırılan bir şey yok.

YAPI
  core/   ROS'suz, birim testlenebilir
    building.py                bina modeli ve yükleyici (analiz 4)
    mission_fsm.py             görev seviyesi durumlar ve insan olayları (7.2)
    elevator_transfer_fsm.py   asansör alt makinesi E0-E14 (7.3), sırayı yönetir
    persistence.py             kalıcı durum: yeniden doğma ve açılış (7.4/5, 6.5)
  nodes/  ince ROS düğümleri (henüz console_scripts'e kayıtlı değil)
    mission_manager.py         core'u ROS'a bağlar, Nav2 ve elevator'a bacak dağıtır
    signal_manager.py          plc/light ve plc/buzzer'ın TEK yayıncısı
    operator_console.py        SSH + tmux terminal arayüzü (14)
  config/building.example.yaml  bina modeli ŞEMASI (sayılar OLCULECEK, tahmin yok)

ARAYÜZ (planlanan; tipler henüz seçilmedi)
  Nav2 NavigateToPose action'ı, elevator manevra arayüzü, /mission/state yayını, insan olayları.
  Standart mesaj yetmezse ayrı bir *_msgs paketi açılır (CONVENTIONS 1.3), şimdi açılmadı.

TESTLER
  colcon test --packages-select mission_manager   (lint + modüllerin ice aktarılabilirliği)

KISITLAR
  Bağımlılıklar: navigation (kat değişimi), elevator (manevra). Asansörün elektronik bağlantısı yok
  (G6): kat ve kapı bilgisi asansörden alınmaz. plc_driver durum çıktısı vermez; sinyalin PLC'ye
  ulaştığı yazılımdan izlenemez.

AYRINTI
  ../../../docs/COK_KATLI_NAVIGASYON_ANALIZI.md   Bölüm 4-7, 12-14
