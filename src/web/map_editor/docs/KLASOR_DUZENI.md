# Klasör düzeni

**BLUF:** Editörün ürettiği her şey `maps/map_editor/` altında tek klasördedir; `maps/` kökünde yeni dosya açılmaz.

```text
KLASOR DUZENI (maps/ altinda editorun TEK klasoru: maps/map_editor/; kokte yeni dosya acilmaz)
  maps/*.yaml/.pgm         eski haritalar, yalniz "Ice aktar" kaynagi (okunur, degismez)
  maps/map_editor/config/  haritalar arasi ayarlar (robot_profile.yaml, alignments.yaml)
  maps/map_editor/maps/<id>/ harita depolari, ayrintisi asagida
  Eski duzende kokte duran <id>/ klasorleri ve robot_profile.yaml ilk acilista buraya
  tasinir (rename, silme yok). Yeni dosya turu icin map_editor/ altinda alt klasor acilir.
  maps/map_editor/maps/<id>/
  raw/              kaynak harita (bir kez yazılır)    active.yaml, activation_log.yaml
  revisions/rNNNN/  map.pgm/.yaml, revision.yaml, operations.json,
                    zones.yaml (map çerçevesi, metre), masks/<katman>.pgm/.yaml,
                    edits.json (filtre işlemleri, rapor, onay, PGM sha256)
  maps/map_editor/maps/<id>/revisions/rNNNN/waypoints.yaml
                    isimli hedef / ara noktalar (geometry_msgs/PoseStamped pose düzeni);
                    etkinleştirmede <id>/waypoints.yaml olarak kopyalanır
```
