# Tablete eklenecekler (çok kat)

**Yapıldı (K33, `MultiFloorTablet`, 2026-12-22):** aşağıdaki maddelerin hepsi tablet sunucusuna ve APK'ya eklendi (sahte sunucuyla tablette denendi; gerçek robotta denenmedi). Ayrıntı `docs/DECISION_LOG.md` K33 ve `src/web/mobile_server/docs/API.md`. Aşağıdaki liste özgün gereksinim notudur.

- **Tüm katların adresleri:** `/agv_manager/all_addresses` (AddressList, `terminal` alanlı). Mevcut `/agv_manager/addresses` olduğu gibi duruyor.
- **Başka kat hedefi:** `go_to_address` artık `<harita>/<adres>` ile başka kattaki adresi kabul eder (asansörü manager seçer).
- **Teslimat:** servis `/agv_manager/mission` (`SetMission`: start, confirm, cancel, go_terminal). Durum: `ManagerState.mission_stops`, `mission_index`, `mission_waiting_confirm`.
- **Teslim onayı:** durak onayı manager'a taşındı (`SetMission` confirm); tabletteki `confirm_pickup` bu akışa bağlanmalı.
- **Asansör durumu:** `elevator_target_floor`, `elevator_exit_door`; "kapı açılmadı" mesajları `ManagerState.message` içinde gelir.
- **Operatör yardımı:** `ElevatorCommand` `confirm` (devam) ve `exit` (asansör bölgesinden çık); "diğer asansöre geç" için `ElevatorCommand` `switch`, "tekrar dene" için `retry` vardır (K32); tablette ikisi de kullanılır.
- **Harita değişimi:** süresince `ManagerState.message` "harita degisiyor" der ve hedefler reddedilir.
