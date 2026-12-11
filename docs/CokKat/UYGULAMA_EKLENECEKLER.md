# Tablete eklenecekler (çok kat)

Şimdilik her şey `agv_console`'da; tablet (`mobile_server`) değişmedi. Yeni APK derlenmedi.

- **Tüm katların adresleri:** `/agv_manager/all_addresses` (AddressList, `terminal` alanlı). Mevcut `/agv_manager/addresses` olduğu gibi duruyor.
- **Başka kat hedefi:** `go_to_address` artık `<harita>/<adres>` ile başka kattaki adresi kabul eder (asansörü manager seçer).
- **Teslimat:** servis `/agv_manager/mission` (`SetMission`: start, confirm, cancel, go_terminal). Durum: `ManagerState.mission_stops`, `mission_index`, `mission_waiting_confirm`.
- **Teslim onayı:** durak onayı manager'a taşındı (`SetMission` confirm); tabletteki `confirm_pickup` bu akışa bağlanmalı.
- **Asansör durumu:** `elevator_target_floor`, `elevator_exit_door`; "kabin dolu" ve "kapı açılmadı" mesajları `ManagerState.message` içinde gelir.
- **Operatör yardımı:** `ElevatorCommand` `confirm` (devam) ve `exit` (asansör bölgesinden çık); "diğer asansöre geç" henüz yok.
- **Harita değişimi:** süresince `ManagerState.message` "harita degisiyor" der ve hedefler reddedilir.
