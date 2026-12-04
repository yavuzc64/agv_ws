# Medya, ses ve teslim onayı

## Teslim onayı
`mission.confirm_pickup: true` iken varıştan sonra tablette "KARGOYU ALDIM" düğmesi çıkar; onaylanmadan tabletten yeni görev kabul edilmez. Bu onay yalnız bu sunucudadır: `agv_manager` ve geliştirici arayüzü bilmez, konsoldan "Adrese git" yine çalışır. Medya kurallarında bu süre `mode: PICKUP` olur, `IDLE` kuralları onaydan sonra çalışır. Düğmesi olmayan eski tablet uygulamasında: Geliştirici sayfası > Görevi iptal et. Sunucu yeniden başlarsa bekleyen onay silinir.

## İçerik
`media.dir` (varsayılan paketin `media/` klasörü) altında `rules.yaml` + `files/`. Değişiklik yeniden başlatmadan okunur. Kural alanları `media/rules.yaml` başındadır.

Dosyalar: ses ogg/mp3/wav, video mp4 (H.264, en çok 720p, faststart), görsel png/jpg. GIF desteklenmez.

    ffmpeg -i girdi -an -c:v libx264 -profile:v baseline -vf scale=-2:480 -pix_fmt yuv420p -movflags +faststart cikti.mp4

## Kapatma ve deneme
- Kalıcı: `ros2 launch mobile_server mobile_server.launch.py media:=false`, ya da `MOBILE_SERVER_MEDIA=false`, ya da yaml `media.enabled: false`. Öncelik: launch > ortam değişkeni > ayar dosyası.
- Deneme: `curl -X POST localhost:8095/api/v1/media/enabled -d '{"enabled":false}'`
- Kural: `curl -X POST localhost:8095/api/v1/media/preview -d '{"rule_id":"engel"}'`
- Tablet yalnız kapatabilir; sunucunun kapattığını açamaz.

## Konuşma sesi
Varsayılan `kadin`. Kalıcı seçim `launch/mobile_server.launch.py` başındaki `VOICE`; tek seferlik `voice:=erkek`. Launch'sız (`npm start`) `media.voice` ya da `MOBILE_SERVER_VOICE`.

Depodaki hedefe özel cümleler yalnız sahte test odaları (`test/fixtures/addresses.yaml`) içindir. Gerçek harita için (kurulum `tools/make_voices.py` başında; robot sürerken çalıştırmayın):

    ~/tts-venv/bin/python -I tools/make_voices.py --out media/files/ses --addresses ~/agv_ws/maps/nav/zemin/addresses.yaml

Üretilmemiş hedefte genel cümle çalar. Adres eklenince betiği yeniden çalıştırın. Modeller ve lisanslar: `media/LISANS.txt`; sesin yapay zekâ ürünü olduğu dinleyenlere belirtilmelidir.

## Döngülü müzik
Dosya `files/muzik/` altına, kuralda `kind: scene` + `music: muzik/<ad>` (`music_volume` 0-1). Durum sürdükçe başa sarar, konuşmada kısılır. Kısa (en çok 2 MB) ogg önerilir. Tablette güncel APK ister.
