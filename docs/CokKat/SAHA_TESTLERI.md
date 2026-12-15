# Çok kat saha denemeleri

**BLUF:** Bölüm A, asansör adımını konsoldan elle yürüterek kat geçişini (harita değişimi + ilk poz) dener. Bölüm B (kendi başına katlar arası sürüş, kabin denetimi, teslimat) yazıldı. Hareketli hiçbir adım robotta denenmedi; önerilen sıra altta.

## A. Elle kat geçişi

**Motor uyarısı:** robot hareket eder. Acil durdurma elinizin altında, kapı ve kabin boş olsun. Hızlar: "Asansöre git" ile oda içi 0,15, binişte 0,30 m/s (`agv_manager/config/elevator.yaml`); kumandayla `autonomy` ayarındaki 0,60 m/s'ye kadar, kabinde yavaş sürün.

### A0. Hazırlık (motorsuz)

```bash
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
export ROS_DOMAIN_ID=42; source install/setup.bash
ros2 launch bringup autonomy.launch.py          # 1. terminal
ros2 launch agv_console agv_console.launch.py   # 2. terminal; tarayıcı: http://<robot-ip>:8090
```

- Editörde iki katın haritasında asansör noktaları olmalı (`web/map_editor/docs/KULLANIM_NOKTALAR.md`), her kat "Yayınla" ile yayınlanmış olmalı. Yayın uyarılarında kapı geometrisi "fark" yazmamalı.
- Konsolda "Asansör paneli": katalogda asansör iki katıyla görünmeli. Görünmüyorsa devam etmeyin.

### A1. Reddetme denetimi (motorsuz)

Robot kabin dışındayken panelde kat seçip "Kata vardık" deyin. Beklenen: `reddedildi: robot kabinde degil`, harita değişmez.

### A2. Kabine giriş

1. Başlangıç katında 2D Pose Estimate verin, taramanın haritaya oturduğunu görün.
2. Ya "Asansöre git" ile (kapı açık onayını panelden verin; robot kabine girip "Kat onayı" beklediğinde **İptal** deyin), ya da kumandayla kabin noktasının üstüne gidin (en çok 0,70 m sapma kabul edilir).
3. Kat düğmesine basın; kabin hareket ederken robota dokunmayın.

### A3. Kat geçişi

1. Hedef kata varınca panelde katı seçip "Kata vardık: haritayı değiştir".
2. Beklenen: konsolda harita ve kat değişir, navigasyon yeniden açılır, poz kendiliğinden gelir ve tarama duvarlara oturur. Oturmuyorsa 2D Pose Estimate ile düzeltip farkı not edin.
3. Kabinden **kumandayla** çıkın.

### A4. Navigasyon denetimi (kritik)

Kabin dışında yakın bir hedef verin; robot gitmeli. Mod "gidiyor" olup robot **kıpırdamıyorsa** 8 Aralık sorunu tekrarlamıştır (`docs/wheel_odom_hata_raporu.md`): sistemi kapatmadan önce o rapordaki "süreç başına port durumu" bilgisini alın, sonra yeniden başlatın.

**Kaydedin:** her denemede poz oturdu mu, kaç cm / derece düzeltme gerekti, A4 sonucu.

## B. Sürüş grubu (dal `Multifloor-drive`)

**Durum:** B1 gerçek robotda (şarj noktasında, sürüş yok) ölçüldü: harita değişimi `reset` 6/6, ~8,6 s; `restart` 6/6, ~17 s. B2-B5 yalnız robotsuz ya da sahte robotla denendi. **Her motor adımında** hız, süre ve e-stop hazırlığını yazın; kabin ve kapı boş olsun. Değişmemiş hızlar: kapı 0,12, kabinden çıkış 0,15, binişte 0,30 m/s.

### B1. Harita değişimi (sürüşsüz)
`ros2 param set /agv_manager map_switch_mode restart|reset` ile iki modu deneyin. Konsolda harita seçin, 2D Pose Estimate verin; mod IDLE'a dönene kadar geçen süreyi yazın. Hata olursa manager günlüğünde "yeniden aciliyor" yazar (otomatik restart yedeği).

### B2. Kabin dolu ve çıkış
1. Kabinde biri varken görev başlatın: robot girmemeli, ~15 s sonra "kabin dolu; devam onayı" beklemeli.
2. Kabin boşalınca "Devam et": denetim yeniden yapılıp girmeli.
3. Görevi kabinde iken iptal edin, mod IDLE olunca "Asansör bölgesinden çık": kalınan yerden dışarı çıkmalı.

### B3. Kat değişimli görev
Konsolda adres seçerek (B4) ya da asansör görevini başka kata başlatarak: kabine giriş, "Kat onayı", harita otomatik değişir, kabinden çıkış, konum doğrulaması. Kapı 120 s açılmazsa asansör "sorunlu" işaretlenir ve görev bırakılır.

### B4. Başka kattaki adres
`go_to_address` ile `<harita>/<adres>`. Robot asansöre gidip kat değiştirir, sonra adrese sürer.

### B5. Teslimat
Asansör panelindeki "Teslimat" alanına `harita/adres, harita/adres` yazıp başlatın. Her durakta "Teslim edildi" deyin; son onaydan sonra terminale dönmeli. Duraklara ulaşılamazsa doğrudan terminale döner.

**Bu bölümde hiçbir adım robotta denenmedi; sahte robotta son sürüş adımları (B4 adrese varış, B5 durakta onay) görülmedi.** Kontrol listesi: masaüstü `todo_asansör.md`.

## C. Önerilen saha sırası ve hareketsiz sonuçlar (2026-12-11)

**Robotsuz yapılanlar (geçti):** birim testleri 1409 test, 0 hata; `scripts/elevator_integration_test.py` (domain 96) hatasız bitti; B1 robotta sürüşsüz ölçüldü.

**Sıra (her adım ayrı onayla, hız ve e-stop yazılarak):**
1. A0, A1 (motorsuz).
2. B1 (motorsuz, iki mod).
3. A2-A4: tek asansörde elle kat geçişi, sonra A4 navigasyon denetimi.
4. B2: kabin dolu ve bölgeden çıkış.
5. B3: kat değişimli görev; ilk seferde hızları değiştirmeden (kapı 0,12, çıkış 0,15, biniş 0,30).
6. B4, sonra B5.

**Henüz doğrulanmamış (sahada özellikle bakın):** konum doğrulamasında (LOC_CHECK) duran robotta ölçüm; B4 son adresin Nav2 sürüşü; B5 durak onayı ve terminale dönüş; kapı zaman aşımında otomatik diğer asansör (yok; elle). **Cevap bekleyen:** yeni asansör hızları, teslim onayı zaman aşımı, iki kapılı asansörde kat başına kapı, kat1 haritası.
