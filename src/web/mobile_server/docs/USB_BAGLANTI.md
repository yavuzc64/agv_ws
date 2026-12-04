# Tableti USB ile bağlama (Wi-Fi kapalı)

Tablet USB kablosuyla sunucu bilgisayarına bağlıdır. `adb reverse`, tabletteki `127.0.0.1:<port>`
adresine gelen bağlantıyı kablo üzerinden bilgisayardaki aynı porta iletir. Root, tablete ek uygulama
ve uygulama güncellemesi gerekmez. Tablete internet vermez; yalnız yönlendirilen portlar erişilir.

## Kurulum (bir kez)

1. Bilgisayar:

       sudo apt install adb
       bash ~/agv_ws/src/web/mobile_server/tools/usb/install.sh
       sudo loginctl enable-linger $USER        # oturum açılmadan da çalışsın

2. Tablet:
   - Ayarlar > Cihaz hakkında > "Yapım numarası"na 7 kez dokun (Geliştirici seçenekleri açılır).
   - Ayarlar > Geliştirici seçenekleri > **USB hata ayıklama** açık.
   - Kabloyu tak; çıkan pencerede **"Bu bilgisayara her zaman izin ver"** işaretle, Tamam.
   - Uygulama > Geliştirici sayfası > sunucu adresi `127.0.0.1:8095` > Kaydet. Sunucu
     varsayılan olarak 8095'te açılır; 8090 `agv_console` web sayfasınındır.
   - Wi-Fi'yi kapat.

## Web konsolu (agv_console, 8090)

Aynı servis 8090'ı da yönlendirir; tablet tarayıcısında `http://127.0.0.1:8090/`. `agv_console`
`0.0.0.0` dinlediği için Wi-Fi'deki bilgisayarlar `http://<robot-ip>:8090/` ile erişmeye devam eder.
Sayfayı bilgisayardan tablette açmak:

    adb shell am start -a android.intent.action.VIEW -d http://127.0.0.1:8090/

Sayfa güncel bir tarayıcı ister (Chrome 88 ya da üstü). Konsol robotu sürebilir ve kimlik
doğrulaması yoktur.

## Denetim

    adb devices                          # cihaz "device" görünmeli
    adb reverse --list                   # tcp:8090 ve tcp:8095
    journalctl --user -u agv-usb-link -f

## Ayar

Varsayılan portlar 8090 ve 8095. Değiştirmek için `systemctl --user edit agv-usb-link`:

    [Service]
    Environment="AGV_USB_PORTS=8095"
    Environment="AGV_TABLET_SERIAL=<adb devices ilk sütunu>"

ardından `systemctl --user restart agv-usb-link`. Seri numarası, bilgisayara başka Android cihaz da
takılıyorsa gerekir.

## Sorun giderme

| Belirti | Çözüm |
|---|---|
| Günlükte "yetkisiz" | Tablet ekranındaki izin penceresini onayla. Pencere çıkmıyorsa USB hata ayıklamayı kapatıp aç. |
| `adb devices` boş | Kablo veri taşımalı (yalnız şarj kablosu olmaz); başka kablo/port dene; `lsusb`'de cihaz görünmeli. |
| Yönlendirme hazır ama uygulama bağlanamıyor | Sunucu çalışıyor mu: `curl localhost:8095/api/v1/health`. Uygulamadaki port aynı mı. |
| Pil zamanla azalıyor | Bilgisayarın USB portu ekran açıkken yetmeyebilir; şarj akımı yüksek port ya da güç verebilen (BC 1.2) USB hub kullan. |

## Kaldırma

    systemctl --user disable --now agv-usb-link
    rm ~/.config/systemd/user/agv-usb-link.service
    adb reverse --remove-all

Wi-Fi'ye dönmek için uygulamadaki adresi yeniden `<robot-ip>:8095` yapmak yeterlidir.
