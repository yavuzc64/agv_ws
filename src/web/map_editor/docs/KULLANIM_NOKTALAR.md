# Hedef ve ara nokta listesi

**BLUF:** Bölge kipinde `W` aracıyla haritaya isimli hedef ve ara noktalar konur; her revizyon bunları `waypoints.yaml` olarak saklar, etkinleştirince `maps/map_editor/maps/<id>/waypoints.yaml` olarak kopyalanır. Navigasyon tarafı bağlanmadı; biçim `geometry_msgs/PoseStamped.pose` ile aynı düzendedir.

## Kullanım
- **Ekle:** `W` aracı (Bölge kipi), boş yere tık. Basılı sürüklersen sürükleme yönü noktanın yönü olur (Shift: 15° adım). Yeni noktanın türü panelde "Hedef" / "Ara" düğmesiyle seçilir.
- **Taşı / döndür:** noktayı sürükle; seçili noktanın ok ucunu sürükle. Her işlem tek geri alma adımıdır (`Ctrl+Z`).
- **İki haritaya da ekle:** iki harita üst üsteyken sahnedeki çubukta bu kutu işaretliyse nokta ekleme/taşıma/silme referans haritaya da (hizalama dönüşümüyle) yazılır; geri alma ikisini birlikte alır. Aynı kutu çizimi ve bölgeleri de kapsar.
- **Sil:** sağ tık veya `Delete`. `Esc` seçimi kaldırır.
- **Düzenle:** sağ panel listesinde noktaya tıkla (haritada ortalanır); kimlik, ad, tür, x, y [m] ve yön [°, saat yönünün tersi +] alanları değişince uygulanır.
- **Kaydet:** noktalar bölgelerle birlikte yeni revizyona yazılır; kaydetmeden önce taslakta tutulur. Haritayı kırpmak/genişletmek noktaları kaydırmaz (koordinat `map` çerçevesinde metredir).

## Asansör noktaları
Nokta panelindeki **Asansör** alanları `properties.elevator`, `role`, `order` ve `door` değerlerini yazar. **Önce Görev'i seçin**: Asansör no (1, 2, 3; kimlik `asansor<no>` olur) boşsa son kullanılan no (yoksa 1), Ara rota sırası boşsa o asansörün sıradaki boş numarası kendiliğinden yazılır. Aynı asansörün aynı kapısında aynı görevden ikinci nokta (Ara rota hariç; kabin asansör başına tek) ya da tekrarlayan ara rota sırası kabul edilmez, panel nedenini söyler. Görev `—` yapılırsa nokta asansörle ilgisiz olur. Liste satırı `Asansör 1: Ara rota 2` biçiminde görünür. Nokta otomatik "Ara nokta" olur (Hedef olsa adres listesine karışırdı). Aynı asansörün noktaları haritada kesikli turuncu çizgiyle sırayla birleşir (door_out → door_in → ara rota → front → cabin); çizgi yayından önce rotanın ön izlemesidir.

| Görev | Nereye konur | Yön |
|---|---|---|
| Oda kapısı dışı (`door_out`) | kapı eksenine, kasadan yaklaşık 1,0 m dışarı; Nav2'nin son hedefi | kapıya bakar |
| Oda kapısı içi (`door_in`) | aynı eksende, kasadan en az 0,7 m içeri | içeri bakar |
| Ara rota (`route`, sıra 1, 2, ...) | `door_in`'den `front`'a düz hat duvara 0,35 m'den fazla yaklaşıyorsa köşelere | önemsiz |
| Asansör önü (`front`) | asansör kapısının ortasından geçen eksende, eşikten yaklaşık 1,0 m geri | kapıya bakar |
| Kabin ortası (`cabin`) | `front` ekseninde, eşikten kabin derinliğinin yarısı kadar içeri; her katta aynı fiziksel yer | **A kapısından içeri** bakar (katlar arası dönüşüm buna dayanır) |

Eksene oturtmak için x ve y alanlarını elle girin: `door_in = door_out + d·(cos yaw, sin yaw)`. Yayın, `door_in` ve `cabin` noktaları eksenden 5 cm'den fazla saparsa hata verir. Her katın haritasına aynı kimlikle en az `front` ve `cabin` konur; oda olan katta kapı noktaları da konur.

**İki kapılı asansör:** Kapı seçimi `B` olan `front` (ve varsa oda noktaları) karşı kapınındır ve kabine ters yönden bakar. Kabin noktası tektir. Bir katta yalnız açılan kapının noktaları konur; asansörün o katta hiç noktası yoksa o kata gitmiyor sayılır. Öncelik ve kapalı/açık ayarı `maps/nav/building.yaml` içindeki `elevators` bölümündedir.

**Terminal:** editörde işaretlenmez; dönülebilecek adresler `maps/nav/building.yaml` içinde kat başına `terminals` listesine adı ya da kimliğiyle yazılır.

**Kat ve yayın:** üst çubukta haritanın katı girilir; "Yayınla" etkin revizyonu o katın navigasyon paketi yapar (`maps/nav/`, `building.yaml`). Sahnenin solundaki oval düğmeler katlar arasında gezdirir; yeşil çerçeve yayınlanmış katı gösterir.

## Dosya biçimi (`waypoints.yaml`)
```yaml
version: 1
frame_id: map
waypoints:
- id: sarj_1              # küçük harf, rakam, _ ; benzersiz (navigasyon bu kimliğe başvurur)
  name: Şarj istasyonu
  type: goal              # goal (varılacak yer) | via (geçilecek ara nokta)
  pose:
    position: {x: 1.2345, y: -3.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.38268, w: 0.92388}   # yalnız z etrafında dönüş
  properties: {}          # serbest ek alanlar (metin, sayı, mantıksal)
```
Sunucu (`map_editor/core/waypoints.py`) kuaterniyonu birim uzunluğa getirir, `x`/`y` bileşenlerini 0 yapar ve `w >= 0` seçer.

## Sınırlar
En çok 500 nokta. Noktalar henüz Nav2'ye veya görev yöneticisine bağlı değildir; origin yaw 0 varsayılır.

**Kolay asansör (önerilen):** Nokta panelinde tür olarak **Asansör**'ü seçin. Haritada kabinin ortasına tıklayıp basılı sürükleyerek A kapısından içeri bakan yönü verin; sol panelde asansör no, tür (tek kapı / çift kapı), kabin derinliği ve ön mesafeyi yazın. Kabin ve kapı önü noktaları aynı eksende kendiliğinden kurulur (eksen sapması olmaz). Aynı numarayla yeniden koyarsanız önceki kabin ve ön noktalar değişir; ön odalı asansörde oda noktalarını (`door_out`, `door_in`, `route`) yine elle koyun, onlara dokunulmaz. Kabin derinliğinin varsayılanı (2,0 m) tahmindir, gerçek değeri girin. Her katta yalnız kabinin o haritadaki yerini koyun; iki haritada aynı koordinat gerekmez, yalnız kapı önünün kabine göre konumu aynı olmalıdır (aynı derinlik ve ön mesafeyi girmeniz yeter).

**Gruplama:** Seçili noktanın "Grup" alanına bir ad yazın (örn. `Teslimat`); liste grup başlıkları altında toplanır ve başlığa tıklayınca katlanır. Asansör noktaları `Asansör N` grubuna kendiliğinden girer.
