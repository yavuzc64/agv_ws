# Çok kat saha denemeleri

**BLUF:** Bölüm A, asansör adımını konsoldan elle yürüterek kat geçişini (harita değişimi + ilk poz) dener. Hiçbiri robotta denenmedi. Bölüm B (kendi başına katlar arası sürüş) grup B yazılınca eklenecek.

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
