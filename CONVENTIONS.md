# Calisma alani kurallari (agent icin)

**BLUF:** `~/agv_ws/src` altinda kod, test, yorum ve README yazarken bu dosyaya uy. Bir kural uygulanamiyorsa veya kurallar cakisiyorsa dur ve kullaniciya sor; kurali kendi basina yorumlama. Donanim degeri gerekirse `docs/hardware.md` yonlendirici dosyasindan ilgili sensor README'sine git; orada yoksa tahmin etme, parametre yap ve sor.

Kaynak numaralari `[S1]` gibi gosterilir, liste en sondadir. Kaynagi olmayan kurallar projenin kendi kararidir.

---

## 1. Paketler

1. Paket adi kucuk harf ve alt cizgiyle yazilir ve ne yaptigini anlatir; `ros` icermez. Surucu paketi `_driver`, interface paketi `_msgs` ile biter. Onek kullanilmaz, mevcut adlar (`bringup`, `roboteq_driver`, `udp_teleop`) oldugu gibi kalir. [S1]
2. Sadece dosya tasiyan paketler (`bringup`, harita, robot tanimi) `ament_cmake` paketidir ve kod icermez; dosyalar `install(DIRECTORY ... DESTINATION share/${PROJECT_NAME})` ile kurulur. [S2]
3. Standart mesajlar (`sensor_msgs`, `geometry_msgs`, `nav_msgs`, RealSense mesajlari) kullanilir. Kendi interface'imiz yalnizca gercek ihtiyac dogunca ve ayri bir `ament_cmake` paketinde tanimlanir; `msg/`, `srv/`, `action/` klasorleri kullanilir. Ihtiyac dogmadan interface paketi ACMA. [S3]
4. Saf Python paketi `ament_python`'dur. Sablonun getirdigi `setup.py`, `setup.cfg`, `resource/<paket>` ve paketle ayni adli ic klasor zorunludur; silme, yeniden adlandirma. [S2]
5. Python paketinde `pyproject.toml`, `requirements.txt` ve benzeri modern Python yapilandirma dosyalari (`tox.ini`, `pytest.ini`, `.flake8`, `MANIFEST.in`) serbesttir. Bunlar Madde 4'teki zorunlu dosyalarin yerine gecmez, onlara eklenir. Notlar: ROS bagimliliklari `package.xml`'de tanimli kalir (rosdep onu okur; `requirements.txt` yalnizca pip bagimliliklari icindir). `pyproject.toml`'a `[build-system]` bolumu eklemeden once colcon ile derlemenin bozulmadigini dogrula.
6. C++ ve Python ayni pakette karisacaksa `ament_cmake` + `ament_cmake_python` kullan; bu durumda `setup.py` ve `setup.cfg` kullanilmaz. Interface uretimi bu pakette yapilmaz. [S4]

---

## 2. Test

- Test dosyalari paketin `test/` klasorunde durur, uretim koduna karismaz: `test/unit/` (ROS gerekmez), `test/node/` (tek node), `test/integration/` (launch_testing).
- Fake ve test yardimcilari `test/` altinda kalir. CMake'te test hedefleri `if(BUILD_TESTING)` icindedir.
- Donanim gerektiren testler varsayilan kapali ve isaretlidir: pytest icin `@pytest.mark.hardware`, gtest icin `HW_` on eki. Donanimsiz ortamda `colcon test` yesil kalmalidir.
- Lint `colcon test` icinde calisir (`ament_lint_auto` + `ament_lint_common`). [S8]
- Test dosyalari da Bolum 3 ve 4'e tabidir: `TEST(...)` makrosu fonksiyon sayilir (ustune tek cumle); Python test fonksiyonuna tek satirlik docstring yazilir.

---

## 3. C++ yorumlari

1. Dokuman yorumlari `/** ... */` ile yazilir. `//` yalnizca govde ici hesap/algoritma aciklamalari (Madde 5) ve TODO (Madde 7) icin kullanilir; ROS 2 stili de dokumanlar icin `/** */`, fonksiyon ici notlar icin `//` onerir. [S5]
2. **Fonksiyon yorumu:** her fonksiyonun tanimin hemen ustunde, mumkunse tek cumle ve tek satir: `/** Cumle. */`. Gerekce, on kosul, guvenlik veya sayisal secim gibi ayrinti gerekiyorsa yorum uzatilabilir; satir siniri yoktur, ama ilk cumle tek basina ozeti vermelidir. `.cpp` icindeki yardimci fonksiyonlar (anonim namespace dahil) da fonksiyondur. Govdesi header'da olan (header-only) fonksiyonlarda yorum bulundugu yerde, header'da fonksiyonun ustunde durur. [S6]
3. **Sinif yorumu:** header'da sinifin ustunde, sinifin gorev tanimi, en fazla 5 satir.
4. **Parametre yorumu:** header'da, birkac kelime. Tercih edilen bicim ayni satirda `/**< ... */`'dir; satir uzunlugu limitini asacaksa yorum hemen ustteki satira `/** ... */` ile yazilir. Uye degisken, yapi alani ve sabitler icin gecerlidir; birim koseli parantezle yazilir: `[m]`, `[s]`. [S6]
5. Header'da 2 (header-only fonksiyon), 3 ve 4 disinda yorum yoktur. `.cpp` govdesinde yorum yoktur; tek istisna karmasik matematiksel hesaplar ve algoritmalardir (kinematik donusumler, filtreler, olcekleme ve entegrasyon adimlari gibi). Bunlarda formulun anlamini, kaynagini, birimlerini ve adim mantigini anlatan satir ici `//` aciklamalari serbesttir; yorum "neden bu formul" ve "hangi adim" sorusunu cevaplar, kodu satir satir tekrar etmez. Hesap/algoritma disinda govdede aciklama gereken bir yer varsa sirayla sunlari yap: (a) o parcayi adi aciklayici bir fonksiyona cikar, (b) sihirli sayiyi adli sabite cevir ve header'da Madde 4 ile belgele, (c) aciklamayi fonksiyon yorumuna ekle.
6. Birim ve cerceve **isimde** yazilir (`speed_mps`, `yaw_rate_rad_s`, `track_width_m`); fonksiyon argumanlari yorumda tek tek anlatilmaz. Cerceve gerekiyorsa (`base_link`, `odom`) fonksiyon cumlesine girer.
7. Istisnalar: kaynak dosya basindaki lisans basligi (`ament_copyright` arar) ve `// TODO(isim): ...` satiri. [S8]
8. Dil: Turkce, ASCII (Bolum 5).

Ornek, header:

```cpp
/**
 * Roboteq surucusune seri port uzerinden komut gonderen ve geri bildirim okuyan istemci.
 * Protokol ayristirma protocol.hpp'dedir; bu sinif yalnizca baglanti ve
 * istek-cevap akisini yonetir.
 */
class RoboteqClient
{
public:
  bool setSpeeds(double left_mps, double right_mps);

private:
  std::string port_;      /**< Seri port yolu. */
  int timeout_ms_;        /**< Cevap bekleme suresi [ms]. */
  double max_speed_mps_;  /**< Yazilim hiz siniri [m/s]. */

  /** Surucuden gelen enkoder sayaci ile teker donusu arasindaki carpan [rad/sayim]. */
  double encoder_rad_per_count_;
};
```

Ornek, `.cpp`:

```cpp
/** Hizlari surucuye yollar; limit asilirsa kirpar ve false doner. */
bool RoboteqClient::setSpeeds(double left_mps, double right_mps)
{
  ...
}
```

Ornek, `.cpp` icinde hesap aciklamasi (Madde 5 istisnasi):

```cpp
/** Govde hizini sol ve sag teker hizlarina cevirir; limit uygulamaz. */
WheelSpeeds DiffDrive::toWheelSpeeds(double linear_mps, double angular_rad_s) const
{
  // Diferansiyel surus kinematigi: teker hizi, govde hizina donme hizinin
  // iz genisliginin yarisiyla carpimi eklenerek veya cikarilarak bulunur.
  const double half_track_m = track_width_m_ / 2.0;
  const double left_mps = linear_mps - angular_rad_s * half_track_m;
  const double right_mps = linear_mps + angular_rad_s * half_track_m;
  return {left_mps, right_mps};
}
```

---

## 4. Python yorumlari

1. Modul, sinif ve her fonksiyon icin Google stili docstring yaz. Bolum basliklari Google'in anahtar kelimeleridir ve aynen kalir (`Args:`, `Returns:`, `Raises:`, `Yields:`, `Attributes:`); icerik Turkce ASCII yazilir. `self` `Args` bolumune yazilmaz. [S7]
2. Ilk satir tek cumledir ve noktayla biter; ardindan bos satir, sonra ayrintilar. [S7]
3. Tum fonksiyonlarda tip ipucu (type hint) vardir; docstring'e tip tekrar yazilmaz.
4. Satir ici `#` yorumu yalnizca "neden" icindir (gerekce, varsayim); "ne yaptigini" anlatan yorum yazilmaz.
5. Bicim PEP 8; `ament_flake8` ve `ament_pep257` gecmelidir. [S5, S8] `ament_pep257` varsayilan ayarinda Google stili docstring'i hata sayar; bu yuzden her pakette `test/test_pep257.py` icinde `--convention google` ile calistirilir (yeni paketlerde uygulandi, eski paketlerde Asama 3'te uygulanacak). Baska bir ignore/select ayari ekleme; gerekirse once sor.

Ornek:

```python
def clamp_cmd(cmd: Twist2D, limits: Limits) -> Twist2D:
    """Hiz komutunu ayarlanan limitlere kirpar.

    Guvenlik mantigi node disinda tutulur; boylece ROS olmadan test edilebilir.

    Args:
        cmd: Istenen hiz (m/s, rad/s), base_link cercevesinde.
        limits: Parametrelerden gelen yazilim limitleri.

    Returns:
        Her bileseni kendi araligina kirpilmis yeni komut.
    """
```

---

## 5. Ortak kurallar

- **ASCII Turkce:** C++ ve Python yorumlarinda ve docstring'lerde Turkce karakter yok: `c g i I o s u` yaz. Derece, arti-eksi gibi ozel simgeler yerine kelimeyle yaz. README bu kuraldan muaftir. Denetim komutu Bolum 8'dedir.
- **TODO:** `TODO(isim): aciklama`. `isim` isi ustlenen kisinin adidir; bilmiyorsan TODO yazma, sor.
- **ROS parametreleri iki yerde belgelenir:** YAML'da satir yorumu ve kodda `ParameterDescriptor` (aciklama + aralik, ASCII Turkce).
- **Guvenlik degerleri** (hiz limiti, watchdog, zaman asimi) icin o degerin neden secildigi, C++'ta fonksiyon yorumunda, Python'da `#` gerekce yorumunda veya YAML satir yorumunda yazilir.

---

## 6. Okunabilirlik

Govdede yorum yalnizca hesap ve algoritmalarda yazildigi icin okunabilirlik buyuk olcude isimlerden ve yapidan gelir.

1. Isimler tam kelimedir; ne tuttugunu veya ne yaptigini soyler. Yaygin kisaltmalar (`imu`, `tf`, `pid`, `rpm`) serbesttir. Fonksiyon adi fiille baslar; `bool` donenler `is_`, `has_`, `can_` ile baslar.
2. Bir fonksiyon tek is yapar. Yaklasik 40 satiri asarsa bolunup bolunemeyecegine bak. [S9]
3. Sihirli sayi yok: adli sabit veya ROS parametresi kullan.
4. Ic ice en fazla 3 seviye; hata ve erken cikis durumlarini fonksiyonun basinda ele alip hizla don.
5. Yorum yazma ihtiyaci doguyorsa once ismi duzelt veya kodu fonksiyonlara bol; karmasik hesap ve algoritmalar bu kuralin istisnasidir (Bolum 3, Madde 5).

---

## 7. README ve dokumanlar

### 7.1 README.txt (her pakette zorunlu)

Her paketin kokunde duz metin `README.txt` vardir ve BLUF duzeninde yazilir: sonuc ve amac ilk cumlede, ayrintilar sonra. Ana nokta basta verilir, aktif cati kullanilir; arka plan, kanit ve cekinceler okuyucu sonucu bildikten sonra gelir. [S10] BLUF ozet degil, durumun veya kararin kendisidir; en fazla 3 cumle. Dil Turkcedir, Turkce karakterler serbesttir. Bolum basliklari buyuk harfle yazilir; icerigi olmayan bolum yazilmaz.

- **Uzunluk (histerezisli):** hedef 50 satirdan kisa olmasidir. 60 satir asilmadikca kisaltmak icin ugrasilmaz; 60'i asarsa 50'nin altina indirilir. Ayrinti `docs/` altina tasinarak kisaltilir.
- **EN COK KULLANILAN CALISTIRMA KONFIGURASYONU** bolumu zorunludur (calistirilan bir sey yoksa, ornegin yalnizca dosya tasiyan pakette, yazilmaz). Paketin sahada en sik kullanildigi hali bastan sona, kopyalanip yapistirilabilir komutlarla verir: derleme, ortam (`ROS_DOMAIN_ID`, `source`), hangi terminalde ne acilacagi ve tipik komut. Motor ya da donanim calistiriyorsa hiz, sure ve e-stop hazirligi da yazilir. `HIZLI BASLANGIC` yalnizca komutlarin kisa listesidir; bu bolum ise tam akistir. Bu kuraldan once yazilmis README'lere bolum, paket bir sonraki duzenlendiginde eklenir.

```text
<paket_adi>

BLUF: <Paket ne yapar, kim kullanir, durumu ve en onemli kisit. En fazla 3 cumle.>

HIZLI BASLANGIC
  <Calistirma komutlari.>

EN COK KULLANILAN CALISTIRMA KONFIGURASYONU
  <Derleme, ortam, terminal terminal tam akis ve tipik komut; motor varsa hiz/sure/e-stop.>

ARAYUZ
  <ad>   <tur/tip>   <yon, birim, kisa aciklama>

TESTLER
  <Nasil calistirilir, donanim testleri nasil acilir.>

KISITLAR
  <Bilinen sorunlar, varsayimlar, bagimliliklar.>

AYRINTI
  docs/<DOSYA>.md   <ne anlatir>
```

### 7.2 Dokuman yerlesimi

- Kok dizinde yalnizca `CONVENTIONS.md`, `ENVIRONMENT_RULES.md` ve `CLAUDE.md` (agent girisi) durur.
- Bir pakete ait ayrintili anlatim yalnizca gercekten gerekiyorsa o paketin `docs/` klasorunde `.md` olarak yazilir; bicim serbesttir. `README.txt` bu dosyalara `AYRINTI` bolumunde isaret eder.
- Paketle ilgisi olmayan guncel dokumanlar (karar gunlugu, donanim yonlendiricisi) `docs/` altindadir.
- Eskimis dokumanlar, eski betikler ve uretici kaynaklari `archive/` altina tasinir; silinmez.
- `src/` altinda paket disinda dokuman durmaz (colcon katman klasorleri yalnizca paket tasir).

---

## 8. Isi bitirmeden once kontrol

```bash
# 1) ASCII disi karakter (cikti bos olmali)
grep -rnP '[^\x00-\x7F]' --include='*.py' --include='*.cpp' --include='*.hpp' src/

# 2) TODO disi satir ici // yorum (hesap/algoritma aciklamalari serbest; hesap disinda cikan yorumlari duzelt; URL ve string icindekiler yanlis alarm verebilir)
grep -rnE '(^|[^:"])//' --include='*.cpp' --include='*.hpp' src/ | grep -v 'TODO('

# 3) Lint ve testler
colcon test && colcon test-result --verbose
```

```bash
# 4) README.txt uzunlugu (60 satiri asan 50'nin altina indirilir) ve kokte yalnizca uc .md
find src -name README.txt -exec wc -l {} +
ls *.md
```

Liste: yeni paketin `README.txt`'si ve calistirma konfigurasyonu bolumu var mi, Python paketinde Bolum 1 Madde 4'teki zorunlu dosyalar duruyor mu, her fonksiyonun ustunde yorum/docstring var mi, yeni sensor `docs/hardware.md` tablosuna eklendi mi.

---

## 9. Sensor yerlesimi

Sensor surucusunu kendimiz yazmiyorsak (resmi apt surucusu varsa) kod yazilmaz, ayar paketi acilir. Bir sensorun bilgisi uc yerde, her biri tek yerde durur:

| Ne | Nerede | Ornek |
|---|---|---|
| Sensore ozgu ayar ve launch (IP, profil, fps, filtre) | `src/hardware/<sensor>_bringup/` | `hokuyo_bringup/config/hokuyo.yaml` |
| Montaj konumu (statik TF), robot geometrisi | `src/description/config/robot.yaml` + `urdf/` | `lidar.x`, `camera.pitch` |
| Hangi sensorlerin birlikte acilacagi, sistem launch'lari | `src/bringup/launch/` | ileride `sensors.launch.py` |

- Kendi surucumuzu yazdigimiz donanim `src/hardware/<ad>_driver` olur (ornek `roboteq_driver`; enkoder burada yayinlanir).
- Sensor fuzyonu ve odometri (EKF vb.) sensor paketine girmez; `src/localization/` altinda kendi paketindedir. Katman yonu: `hardware` (ham veri) -> `localization` -> `navigation`.
- Cerceve adlari iki yerde gecerse (ornek `laser_link`) her iki dosyada yorumla birbirine isaret edilir.

---

## 10. Kaynaklar

- **S1** REP 144, ROS paket adlandirma: https://reps.openrobotics.org/rep-0144/
- **S2** ROS 2 paket gelistirme rehberi (`setup.py`/`setup.cfg` zorunlulugu, karma pakette kullanilmamasi): https://docs.ros.org/en/iron/How-To-Guides/Developing-a-ROS-2-Package.html ve Python ogreticisi (`setup.cfg`'nin `lib` altina kurulum nedeni): https://github.com/ros2/ros2_documentation/blob/iron/source/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.rst
- **S3** Ozel interface ogreticisi: https://docs.ros.org/en/lyrical/Tutorials/Beginner-Client-Libraries/Custom-ROS2-Interfaces.html ve Jazzy interface paketi: https://ros2-tutorial.readthedocs.io/en/latest/create_interface_package.html
- **S4** ament_cmake_python, Jazzy: https://docs.ros.org/en/jazzy/How-To-Guides/Ament-CMake-Python-Documentation.html
- **S5** ROS 2 kod stili, Jazzy (`/** */` ve `///` belge yorumlari, sinif ve fonksiyon ici notlar icin `//`; Python icin PEP 8): https://docs.ros.org/en/jazzy/The-ROS2-Project/Contributing/Code-Style-Language-Versions.html
- **S6** Doxygen belgeleme (`/**<` uye sonrasi yorum; belgenin tanimin onune yazilabilmesi): https://www.doxygen.nl/manual/docblocks.html
- **S7** Google tarzi docstring ornegi (Sphinx Napoleon): https://www.sphinx-doc.org/en/master/usage/extensions/example_google.html
- **S8** ament_lint_common (copyright, cpplint, flake8, pep257 vb.): https://docs.ros.org/en/jazzy/p/ament_lint_common/doc/index.html
- **S9** Google C++ Style Guide, "Write Short Functions" (yaklasik 40 satir ustu icin bolmeyi dusun; kesin sinir yok): https://android-review.linaro.org/plugins/gitiles/platform/external/google-styleguide/+/a1cc73825636ed9661b9e71ca8d11d329c0b48af/cppguide.xml (eski bir kopya; guncel surum google.github.io/styleguide/cppguide.html)
- **S10** BLUF ve AR 25-50: https://en.wikipedia.org/wiki/BLUF_(communication) ve https://matthewstrom.com/writing/bluf
