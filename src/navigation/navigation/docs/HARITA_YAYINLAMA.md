# Harita yayınlama (editörden navigasyona)

**BLUF:** Navigasyon editörün çalışma alanını görmez; yalnız `maps/nav/<map_id>/` altındaki yayınlanmış paketi okur. Editörde düzenle, `publish_map` ile yayınla, commit'le, robotta `reload_map` çağır. Tek parametre `map_id` (`manager.yaml`).

## Dizinler
- `maps/map_editor/` editör çalışma alanı (revizyonlar, taslaklar): **git dışı**.
- `maps/nav/<map_id>/` yayınlanmış paket: **git'e girer** (`.gitignore`: `maps/*`, `!maps/nav/`).

## Editörde katman rolleri
Her bölge katmanına özellik olarak `role` verilir; rolsüz katman yayınlanmaz (uyarı çıkar).

| `properties.role` | Anlamı | Pakette |
|---|---|---|
| `keepout` | yasak ve girilmez alan | aynı roldeki katmanlar en büyük değerle `keepout.pgm/.yaml` olur |
| `speed` | yavaşlama (değer = yüzde sınır) | `speed.pgm/.yaml` |
| `fast` | geniş mod, hız artışı bölgesi | `zones.yaml` |
| `gate` | geçit bölgesi (kapı) | `gates.yaml`; isteğe bağlı özellikler: `width_m` (kapı genişliği), `room_side` (`a` ya da `b`, varsayılan `b`: hedefin "oda" sayıldığı taraf), `reach_m` (oda bölgesinin eksen boyu, varsayılan 3), `lateral_m` (iki yana yarım genişlik, varsayılan 2) |

## Noktalar
- `type: goal` nokta adres olur (`addresses.yaml`). Oda numarası `properties.room` ile verilir (tablet girişi).
- Geçit uçları (A ve B geçit **çokgeninin dışında** olmalı; çıkış kurtarması bu uçlara gider ve bölge içinde kalırsa döngüye girer): iki `type: via` nokta, `properties.gate: <geçit bölgesinin kimliği>` ve `properties.end: a` ya da `b`. A pozunun yönü B'ye bakmalıdır. Ucu eksik ya da tekrarlı geçit yayını durdurur.

## Adımlar
1. Editörde düzenle, kaydet, etkinleştir.
2. `ros2 run navigation publish_map <editör_id> --as <map_id> --floor 0 [--revision r0003]` (revizyon verilmezse editörün etkin revizyonu).
3. `git add maps/nav/<map_id> && git commit`.
4. Robotta `git pull`, sonra: `ros2 service call /agv_manager/reload_map std_srvs/srv/Trigger`. Yalnız IDLE iken kabul edilir; paket özeti değiştiyse navigasyon ve dolaşma grupları yeniden açılır, kayıtlı poz geçersiz olur ve ilk poz beklenir.

## Paket biçimi
`manifest.yaml` (sürüm, `map_id`, `floor`, kaynak, dosya özetleri, `bundle_sha`, roller), `map.yaml/.pgm`, `keepout.*`, `speed.*` (yalnız ilgili katman varsa), `zones.yaml`, `addresses.yaml`, `gates.yaml`. Yükleme dosya özetlerini denetler; elle değiştirilmiş paket reddedilir. Kod: `navigation/core/map_bundle.py`.

## Adrese git
`ros2 service call /agv_manager/go_to_address agv_nav_msgs/srv/GoToAddress "{address: oda_204}"` (kimlik, `<map_id>/<kimlik>` ya da oda numarası). Liste: `/agv_manager/addresses` (transient_local).

## Eski kullanım
`navigation.launch.py` artık `map:=`, `keepout_mask:=`, `speed_mask:=` almaz; `map_id:=` ve `maps_root:=` alır. `make_blank_mask` kaldırıldı.
