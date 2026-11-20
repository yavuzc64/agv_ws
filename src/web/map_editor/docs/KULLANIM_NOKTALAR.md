# Hedef ve ara nokta listesi

**BLUF:** Bölge kipinde `W` aracıyla haritaya isimli hedef ve ara noktalar konur; her revizyon bunları `waypoints.yaml` olarak saklar, etkinleştirince `maps/map_editor/maps/<id>/waypoints.yaml` olarak kopyalanır. Navigasyon tarafı bağlanmadı; biçim `geometry_msgs/PoseStamped.pose` ile aynı düzendedir.

## Kullanım
- **Ekle:** `W` aracı (Bölge kipi), boş yere tık. Basılı sürüklersen sürükleme yönü noktanın yönü olur (Shift: 15° adım). Yeni noktanın türü panelde "Hedef" / "Ara" düğmesiyle seçilir.
- **Taşı / döndür:** noktayı sürükle; seçili noktanın ok ucunu sürükle. Her işlem tek geri alma adımıdır (`Ctrl+Z`).
- **İki haritaya da ekle:** iki harita üst üsteyken sahnedeki çubukta bu kutu işaretliyse nokta ekleme/taşıma/silme referans haritaya da (hizalama dönüşümüyle) yazılır; geri alma ikisini birlikte alır. Aynı kutu çizimi ve bölgeleri de kapsar.
- **Sil:** sağ tık veya `Delete`. `Esc` seçimi kaldırır.
- **Düzenle:** sağ panel listesinde noktaya tıkla (haritada ortalanır); kimlik, ad, tür, x, y [m] ve yön [°, saat yönünün tersi +] alanları değişince uygulanır.
- **Kaydet:** noktalar bölgelerle birlikte yeni revizyona yazılır; kaydetmeden önce taslakta tutulur. Haritayı kırpmak/genişletmek noktaları kaydırmaz (koordinat `map` çerçevesinde metredir).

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
