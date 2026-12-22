# Harita yayınlama (editörden navigasyona)

**BLUF:** Navigasyon editörün çalışma alanını görmez; yalnız `maps/nav/<map_id>/` altındaki yayınlanmış paketi okur. Editörde düzenle, `publish_map` ile yayınla, commit'le, robotta `reload_map` çağır. Tek parametre `map_id` (`manager.yaml`).

## Dizinler
- `maps/map_editor/` editör çalışma alanı (revizyonlar, taslaklar): **git dışı**.
- `maps/nav/<map_id>/` yayınlanmış paket: **git'e girer** (`.gitignore`: `maps/*`, `!maps/nav/`).

## Editörde katman rolleri
Editör ve navigasyon aynı etiketi kullanır: katmanın `purpose` özelliği. Editör şablonları bunu kendiliğinden yazar. `purpose` olmayan katman yayınlanmaz (uyarı çıkar); tanınmayan değer yayını durdurur.

| `properties.purpose` | Editör şablonu | Pakette |
|---|---|---|
| `keepout` | Girilmez bölge | aynı etiketli katmanlar en büyük maske değeriyle `keepout.pgm/.yaml` olur |
| `speed_limit` | Yavaş bölge | `speed.pgm/.yaml`; hız yüzdesi katmanın **maske değerinden** alınır (`speed_percent` okunmaz) |
| `safe` | Güvenli bölge | hızlı bölge (geniş mod, hız artışı), `zones.yaml` |
| `gate` | şablon yok, "Özel bölge" açıp özelliği elle yaz | `gates.yaml`; isteğe bağlı özellikler: `width_m` (kapı genişliği), `room_side` (`a` ya da `b`, varsayılan `b`: hedefin "oda" sayıldığı taraf), `reach_m` (oda bölgesinin eksen boyu, varsayılan 3), `lateral_m` (iki yana yarım genişlik, varsayılan 2) |

Eski `role` özelliği artık okunmaz; kalmasında sakınca yoktur.

## Yavaş bölge: hız ve plan maliyeti

Tek maske iki işe yarar: robot bölgede yavaşlar ve global planlayıcı bölgeyi pahalı sayar.

1. **Seçim:** editör → Bölge kipi → "Yavaş bölge" şablonu (`purpose: speed_limit`, maske değeri 50) → çokgen → kaydet → revizyonu etkinleştir.
2. **Yayın:** aşağıdaki adımlar; bölge `speed.pgm` içinde maske değeri olarak durur.
3. **Maske:** `speed_filter_mask_server` → `/speed_filter_mask` (0–100).
4. **Hız:** `speed_costmap_filter_info_server` (tip 1) → global `SpeedFilter` → `/speed_limit` → controller; yerel planlayıcı maskeyi fren zarfı için de okur. Hız sınırı = 100 − değer [%].
5. **Maliyet:** `slow_cost_filter_info_server` (tip 0) → global costmap `slow_cost_filter` (ikinci `KeepoutFilter`). Hücre maliyeti = değer × 254 / 100 (50 → 127).
6. **Planlayıcı (NavFn):** hücre ağırlığı 50 + 0,8 × maliyet. Boş hücreye göre katsayı = 1 + 0,0406 × değer:

| Maske değeri | Hız sınırı | Plan maliyeti |
|---|---|---|
| 25 | %75 | 2 kat |
| **50** | %50 | **3 kat** |
| 75 | %25 | 4 kat |
| 100 | durur | **yasak bölge; yazmayın** |

- Hız ve maliyet aynı değere bağlıdır; ayrı ayarlanamaz.
- Yol, bölge dışı seçenek bölge içi yolun katsayı katından kısaysa dolaşır; tek yol bölgeyse yine geçer. Hedef bölge içinde olabilir.
- Maliyet duvar şişirmesine eklenmez, büyük olan geçerlidir; bölgeden kaçan yol duvara daha yakın geçebilir.
- Etkilenenler: global planlayıcı ve dolaşma planlayıcısı. Etkilenmeyenler: yerel costmap, controller engel denetimi, collision monitor, kurtarmalar, lokalizasyon.
- Değer yalnız yeni hedefte ya da yeniden planda yola yansır. Mevcut bölgeler için yeniden yayın gerekmez.
- Haritada ince şerit bölgeler varsa planlayıcı artık yanlarından dolaşmaya çalışır; istenmiyorsa bölge yolu enine kapatmalı ya da kaldırılmalıdır.

## Noktalar
- `type: goal` nokta adres olur (`addresses.yaml`). Oda numarası `properties.room` ile verilir (tablet girişi).
- Geçit uçları (A ve B geçit **çokgeninin dışında** olmalı; çıkış kurtarması bu uçlara gider ve bölge içinde kalırsa döngüye girer): iki `type: via` nokta, `properties.gate: <geçit bölgesinin kimliği>` ve `properties.end: a` ya da `b`. A pozunun yönü B'ye bakmalıdır. Ucu eksik ya da tekrarlı geçit yayını durdurur.


## Asansör noktaları (`elevators.yaml`)
Hepsi `type: via`. `properties.elevator` asansör kimliği (bütün katlarda aynı), `properties.role` rol, `properties.door` kapı (`a` ya da `b`, boşsa `a`), route için `properties.order`. Editörde nokta panelindeki Asansör alanlarından girilir (`src/web/map_editor/docs/KULLANIM_NOKTALAR.md`).

- `cabin`: her katta asansör başına **bir** tane; kabin ortasında, yönü **A kapısından içeri** bakar. Katlar arası poz dönüşümü bu noktaya dayanır.
- Her kapı için: `front` (zorunlu; kapı önü, kapıya bakar), `door_out` (oda kapısı dışı), `door_in` (kapı ekseninde, içeride), `route` (1, 2, ... kapıdan asansöre). `door_out` ile `door_in` yalnız oda olan kapıda ve birlikte. Karşılıklı iki kapılı asansörde B kapısının `front` noktası kabine A'nın tersinden bakar.
- Bir katta asansörün noktası yoksa asansör o kata gitmiyor sayılır.

Yayın hata verir: eksik ya da tekrar eden rol, bilinmeyen kapı, route sırası tekrarı, `door_in` kapı ekseninden ya da `cabin` kapı önü ekseninden 0,05 m'den fazla sapmışsa ya da eksenin gerisindeyse. Uyarı verir (yayın sürer): oda hattında 0,35 m içinde dolu hücre; `front` yönü kabin yönüyle uyumsuz; aynı asansörün başka kattaki kapı geometrisi kabine göre 0,10 m ya da 5°'den farklı; asansör tek katta; katalogda yok.

## Bina dosyaları (`maps/nav/`)
- `building.yaml`: binanın tek ayar dosyası. Yayın yalnız `floors.<kat>.map_id` yazar (paket başka kata yayınlanırsa kaydı terminalleriyle taşınır); diğer alanlar elle düzenlenir. Eşleme değişince dosya yeniden yazılır, elle eklenen yorumlar silinir.

```yaml
home_floor: '-1'            # bulunulan katta terminal yoksa dönülen kat
floors:
  '-1':
    map_id: zemin           # yayın yazar
    terminals: [Şarj istasyonu]   # adres adı ya da kimliği
elevators:
  asansor1:
    priority: 10            # büyük olan önce
    enabled: true           # false: hiç seçilmez
    door_wait_timeout_s: 120.0    # [s]
```

Dosya yanlış yazılırsa (girinti, `terminals` liste değil, `priority` sayı değil) manager ve konsol nedeni söyler, kat bilgisi boş kalır ve yayın dosyanın üstüne yazmadan reddedilir. `terminals`, `home_floor` ve asansör ayarları şu an sürüşü etkilemez (grup B). Değişiklikten sonra konsolda "Haritayı yeniden yükle" deyin.

## Adımlar
1. Editörde düzenle, kaydet, etkinleştir, katı girin.
2. Editörde "Yayınla" düğmesi, ya da komut satırından `ros2 run navigation publish_map <editör_id> --as <map_id> --floor 0 [--revision r0003]` (revizyon verilmezse editörün etkin revizyonu).
3. `git add maps/nav && git commit`.
4. Robotta `git pull`, sonra: `ros2 service call /agv_manager/reload_map std_srvs/srv/Trigger`. Yalnız IDLE iken kabul edilir; paket özeti değiştiyse navigasyon ve dolaşma grupları yeniden açılır, kayıtlı poz geçersiz olur ve ilk poz beklenir.

## Paket biçimi
`manifest.yaml` (sürüm, `map_id`, `floor`, kaynak, dosya özetleri, `bundle_sha`, roller), `map.yaml/.pgm`, `keepout.*`, `speed.*` (katman yoksa boş maske; böylece harita Nav2 kapanmadan değişebilir), `zones.yaml`, `addresses.yaml`, `gates.yaml`, `elevators.yaml` (yalnız asansör noktası varsa). Yükleme dosya özetlerini denetler; elle değiştirilmiş paket reddedilir. Kod: `navigation/core/map_bundle.py`.

## Adrese git
`ros2 service call /agv_manager/go_to_address agv_nav_msgs/srv/GoToAddress "{address: oda_204}"` (kimlik, `<map_id>/<kimlik>` ya da oda numarası). Liste: `/agv_manager/addresses` (transient_local).

## Eski kullanım
`navigation.launch.py` artık `map:=`, `keepout_mask:=`, `speed_mask:=` almaz; `map_id:=` ve `maps_root:=` alır. `make_blank_mask` kaldırıldı.
