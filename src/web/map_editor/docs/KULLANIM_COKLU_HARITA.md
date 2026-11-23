# Çoklu harita, üst üste düzenleme, seçim-dönüşüm ve ölçüm

**BLUF:** Birden çok katın haritası sekmelerde açık tutulur; biri etkindir, öbürü istenirse üstüne yarı saydam konur (hizalanır, farkı görülür, iki kata birden çizilir). Kayan veya eğik bir bölge seçilip döndürülür/taşınır. Ölçüm aracı her kipte çalışır. Kat hizalaması varsayılan olarak haritalara **yazılmaz**; kalıcı yapmak için panelde **Hizalamayı haritaya uygula** kullanılır (referansın yeni revizyonu hizalı yazılır, ayrıntı aşağıda); `maps/map_editor/config/alignments.yaml` dosyasında durur. Karar kaydı: `docs/DECISION_LOG.md` K22.

## Dosya yerleşimi

`maps/map_editor/` editörün tek klasörüdür (kökte yeni dosya açılmaz): `maps/<id>/` harita depoları, `config/` robot profili ve kat hizalamaları (`alignments.yaml`). `maps/` kökündeki eski haritalar yalnız "İçe aktar" kaynağıdır. Nav2'nin okuyacağı yol `maps/map_editor/maps/<id>/map.yaml`.

## Çoklu harita ve sekmeler

- Üst çubuktaki harita listesinden bir harita seçmek onu **yeni sekmede** açar (en çok 4); sekme değiştirmek değişiklikleri atmaz. Her harita kendi geçmişine, taslağına, analiz sonucuna ve kamerasına sahiptir. Kaydedilmemiş harita sekmede ● ile görünür; kapatırken onay sorulur. Son açık harita kapatılamaz.
- Kaydet/Etkinleştir etkin haritaya uygulanır. İki haritayı ayrı ayrı kaydet (her biri kendi revizyonu).

## Üst üste görünüm (iki harita açıkken sağ panelde "Üst üste")

1. **Referans** listesinden öbür haritayı seç. Kipler: **Renkli** (referansın dolusu pembe), **Normal** (yarı saydam), **Fark** (yeşil: yalnız etkinde dolu, kırmızı: yalnız referansta dolu, gri: ikisinde de). `I` tuşunu basılı tutmak yalnız referansı gösterir.
2. **Hizala:** *Elle hizala* (sahnedeki "Üst üste" çubuğunda **Ayarlar** ile açılan Çoklu harita panelinden; sol sürükle: kaydır; **sağ sürükle: döndür** [pivot referansın merkezi, `Alt`+sol tık ile istenen noktaya sabitlenir, açı imlecin yanında yazar, Shift: 10 kat ince]; `Alt`+tekerlek: 0.5° döndür; `Q`/`W`: döndür [Shift: ince], `P`: nokta çifti kipi: referanstaki bir detaya, sonra olması gereken yere tıkla; `Enter` uygular), sayısal Δx/Δy/açı alanları, *İnce ayar* (dış duvarlara göre otomatik; önce yaklaşık hizala; asansör odası gibi farklar sonucu bozmaz), *Sıfırla*.
3. **Hizalamayı kaydet** → `alignments.yaml` (yöntem, RMS, ham harita özeti; ham harita değişirse "eski" görünür; önceki değerler `history`de kalır). Hizalama haritaların origin'ine ve piksellerine **dokunmaz**.
4. `U` (veya *Etkin ↔ referans*) etkin katı değiştirir; ekrandaki görüntü yerinde kalır.
5. Çözünürlükler farklıysa üst üste gösterilmez.

## İki kata birden çizim ve kata kopyalama

- **İki kata birden çiz** (panel onay kutusu; açıkken sahne pembe çerçeveli): her çizim/silme/şekil/kova hizalanmış konumda referans haritaya da yazılır. İki ayrı geçmiş girdisi olur ama **tek geri alma** ikisini birlikte alır (öbür haritada daha yeni bir işlem varsa uyarır).
- **Öbür kata kopyala** (Seç ve dönüştür paneli): seçimi (yoksa panoyu) referansa aynı dünya konumunda yazar; referansın geçmişine tek girdi eklenir. **Seçili bölgeyi öbür kata kopyala** (Üst üste paneli): bölge ve gerekirse katmanı referansa taşır.
- **Asansör iş akışı:** kat 1'de asansörü seç → *Öbür kata kopyala* → `U` ile kat 2'ye geç → *Fark* kipinde uyuşmayan duvarı gör, gerekirse düzelt → iki haritayı ayrı kaydet.

## Seç ve dönüştür (`J`, Piksel kipi)

Araç seçilince sağ panel **yalnızca bu araca ait** olur (başlık "Seç ve dönüştür"; piksel ayarları, üst üste, kısayol tablosu gizlenir). Panel işin sırasıyla ilerler: **1 Seç · 2 Döndür · 3 Taşı · 4 Çevir/hizala · Adımlar · Seçenekler · Pano · Tuval**.

- **Seç:** dikdörtgen (görünüm dönükse eğik), kement (çift tık/`Enter`), değnek (aynı değerli bağlı bölge). Shift ekler, Alt çıkarır. Seçilir seçilmez haritada **çerçeve, üstte mavi yuvarlak döndürme tutamacı ve sarı ✛ dönme merkezi** görünür; altında kısa ipucu yazar.
- **Döndür:** mavi tutamacı sürükle (Shift: 5° adım, sürerken açı yazar) ya da panelden ⟲/⟳ 90°, 15°, 1° düğmeleri, "Toplam açı" kutusu (mutlak açı), `Q`/`W` (±0.5°, Shift ±0.1°). Merkez varsayılan olarak seçimin ortasıdır; **Ctrl+tık** veya "Merkezi haritadan seç" ile haritada herhangi bir noktaya taşınır ("Merkeze al" geri koyar). Ortadan tutup sürüklemek her zaman **taşır** (merkez işareti sürüklenmez).
- **Taşı:** seçimi sürükle (donmesiz taşımada tam hücre adımı), panelde ok düğmeleri (adım 1/5/20 hücre) ve ok tuşları (Shift: 10 kat), "Toplam Δx/Δy" kutuları (mutlak konum).
- **Çevir / hizala:** Yatay/Dikey çevir; **2 nokta ile hizala** (seçimde iki nokta K1, K2, sonra olması gereken iki nokta H1, H2).
- **Her adım ayrı geri alınır:** taşıma, her döndürme, çevirme, ok vuruşu, açı/konum kutusu, hizalama ve yapıştırma ayrı birer geri alma girdisidir (`Ctrl+Z` / `Ctrl+Shift+Z`, panelde "Adımlar" listesi ve düğmeleri). Değişiklik **anında** haritada görünür (uygula düğmesi yoktur); sürüklerken harita canlı güncellenir, bırakınca tek adım olur, `Esc` sürüklemeyi iptal eder. Adımlar arasındaki durum her seferinde **orijinal parçadan** hesaplanır: art arda döndürme kalite kaybettirmez (3° + 2° = doğrudan 5°), başka içeriğin üstünden geçip geri gelinirse alttaki içerik geri gelir, orijinal konuma/açıya dönmek orijinali birebir verir. Başka bir bölge seçmek veya araç değiştirmek oturumu bitirir; eski adımlar yine `Ctrl+Z` ile geri alınır (seçim sıfırlanır).
- **Seçenekler:** eski yer bilinmeyen (varsayılan) / boş / dokunma (kopya) (ilk adımdan sonra değişmez); **Duvarları koru:** eğik döndürmede 1 hücrelik duvar kopmaz (en çok 1 hücre kalınlaşır); **İçindeki bölgeleri de taşı:** bölge çokgenleri her adımda aynı dönüşümle taşınır (hücre ve bölge girdisi birlikte geri alınır; çevrilen parçada bölgeler taşınmaz).
- **Pano:** `Ctrl+C/X/V`, `Ctrl+Shift+V` aynı yere; Sil (`Delete`); Öbür kata kopyala. Yapıştırma ilk adımdır, sonra taşı/döndür adımları eklenir. Çıktı yalnız 0/205/254 değerlerini içerir. İki kata birden çizim açıkken bile seçim dönüşümleri yalnız etkin haritaya yazılır.

## Tuval (kırp / genişlet)

Seçim panelinde *Tuval*: **Seçime kırp**, **İç alana kırp** (F4 iç alanı: `T` ile koyduğun tohumlar, yoksa en büyük boş bölge; bbox + 1 hücre duvar + pay), **Bilinen alana kırp** (bilinmeyen olmayan hücrelerin sınır kutusu + pay), **Genişlet** (her kenara pay kadar bilinmeyen). Kırpma haritayı büyütmez (harita sınırına kırpılır); büyütmek için *Genişlet*. Hücrelerin dünya koordinatı değişmez, `origin` yeniden hesaplanır; sunucu kaydı `canvas` bilgisiyle (`revision.yaml`, `edits.json`) saklar. Geri alınabilir. Kaydedince revizyon yeniden yüklenir (geri alma geçmişi sıfırlanır). Etkinleştirirken origin'in değiştiği uyarılır: robota yüklemeden önce AMCL ilk pozunu ve kat hizalamasını kontrol et.

## Ölç (`O`, her kip)

Mesafe, çoklu çizgi, yarıçap (3 nokta), açı, alan, açıklık (boş noktada en dar geçit + robot geçer mi). `Tab` alt aracı değiştirir, Shift 15° kilit, `Enter` sabitler, `Esc` çıkar. Mesafe/çoklu çizgide ilk noktadan sonra **uzunluk yazılıp** (örn. `1.25`) `Enter` ile imleç yönünde o uzaklığa nokta konur. Nokta yakalama: otomatik / hücre merkezi / köşesi / duvar kenarı / serbest. Sabitlenen ölçümler (sol alt "Ölçüler") her kipte görünür ve harita başına tarayıcıda saklanır. Çizgi, dikdörtgen, elips ve çokgen araçları uzunluk/açıyı canlı gösterir. **Sayısal giriş:** çizgi/dikdörtgen/elips sürüklenirken uzunluk (`1.25`) veya `1.2x0.8` [m] yazılıp `Enter` ile tam ölçü verilir. **Elips** (`K`, Piksel kipi): sınır dikdörtgenini sürükle, Shift daire, `C` dolu/çerçeve. Üst üste referans açıkken referans katın sabit ölçümleri de pembe olarak (hizalama dönüşümüyle) görünür.

## Sınırlar

- **Analiz penceresi:** F6/F7 analizi tüm ızgarada değil "bilinen alan + 2 m pay" penceresinde hesaplanır (çıktı tam boyuta açılır). Sebep: bilinmeyen engel sayılmıyorsa haritanın bilinmeyen kenarı "geçilebilir" olup iskelet çıkarımı 4000×4000'de dakikalar sürüyordu. Pencere içi sonuçlar tam ızgara sonucuyla aynıdır (test); tek fark bilgi amaçlı "ana bölge alanı"nın pencere içi alan olmasıdır. Büyük haritada süre bilinen hücre sayısıyla doğrusal artar (1.1 M hücre ≈ 10 sn, 11.4 M ≈ 100 sn; baseline + rapor, headless Chrome). Çalışan analiz iptal edilemez; çok büyük haritada "Otomatik" kutusunu kapatıp elle çalıştır. Tamamı "boş" 16 M hücrelik yapay harita hâlâ çok yavaştır.
- İki kata birden çizim yalnız iki haritada da açıkken çalışır; sekme kapatılırsa bağlı geri alma kopar.
- Boyutu değişen haritada kayıt sonrası geri alma geçmişi sıfırlanır; kırpma/genişletme sonrası analiz baseline'ı o andaki harita olur.
- Robot üzerinde ve kullanıcının tarayıcısında denenmedi; ölçümler yazılımsal çizimli (SwiftShader) headless Chrome'da yapıldı.

## Hizalamayı haritaya kalıcı uygulama
Çoklu harita panelindeki **Hizalamayı haritaya uygula**, referans haritanın **yeni bir revizyonunu** etkin haritanın çerçevesinde yazar; eski revizyonlar silinmez. Bundan sonra o revizyon her yerde (Nav2, bölgeler, noktalar) hizalı konumuyla açılır.
- **Açı 0 ise:** pikseller aynen kalır, yalnız `origin` kayar (kayıpsız).
- **Açı varsa:** Nav2 origin yaw'ı yok saydığı için pikseller yeniden örneklenerek döndürülür (duvarlar korunur, en çok 1 hücre kalınlaşabilir); tuval genişler, boşluk bilinmeyen olur. İki haritanın çözünürlüğü aynı olmalıdır.
- **Bölgeler ve noktalar** aynı dönüşümle taşınır (noktaların yönüne açı eklenir).
- **Ön koşul:** referans haritada kaydedilmemiş değişiklik olmamalı. Uygulamadan sonra o hizalama çifti özdeş olur; referansın diğer haritalarla çiftleri bileşke ile güncellenir.
- Revizyon etkin yapılmaz: Nav2 için **Etkinleştir** gerekir. Geri dönmek için eski revizyonu etkinleştirmek yeter. Kayıtta `revision.yaml`'a `realign` (dönüşüm, eski boyut) yazılır.

## Hizalama paneli: adımlar ve geri alma
Panel sırayla çalışır; sırası gelmemiş düğme kapalıdır ve üstüne gelince nedenini yazar. Tüm düğmelerin üstünde açıklama çıkar.
1. **Hizala:** *Elle hizala* (açıkken düğme ve çubuktaki "Hizala" vurgulu), *İnce ayar*, *Sıfırla*. Her kaydırma, döndürme, tekerlek/Q-W adımı, sayı girişi, nokta çifti ve ince ayar ayrı bir adımdır: **↶ Geri al / ↷ Yinele** düğmeleri veya Elle hizala açıkken `Ctrl+Z` / `Ctrl+Shift+Z` (bu sırada harita geçmişine dokunulmaz).
2. **Hatırla (Hizalamayı kaydet):** hizalamayı `alignments.yaml`'a yazar, haritalara dokunmaz. Değişiklik yokken kapalıdır.
3. **Kalıcı yap (Hizalamayı haritaya uygula):** önce 2 yapılmış olmalı (ve referansta kaydedilmemiş değişiklik olmamalı), yoksa kapalıdır.

## Sekmeler, görünüm ve üst üste davranışı
- **Görünüm dünyada sabit:** sekme değiştirince (veya yeni harita açınca) ekran aynı dünya noktasını aynı yönde gösterir; hizalama varsa (kaydedilmemiş olsa bile) onunla, yoksa iki harita da `map` çerçevesinde sayılır. Böylece origin işareti (kırmızı x, yeşil y) haritalar arasında "dönmüş" görünmez. Çözünürlükler farklıysa haritanın kendi son görünümü kullanılır.
- **Üst üsteyken sekmeye tıklamak:** üstteki (referans) haritanın sekmesine tıklamak rolleri değiştirir (o harita altta/etkin olur, öbürü üste geçer; `U` ile aynı). Başka bir sekmeye tıklamak yalnız alttaki haritayı değiştirir, üst üste görünüm açık kalır.
- **Kaydedilmemiş hizalama** harita değiştirince kaybolmaz; çift başına bellekte tutulur, o çifte dönünce geri gelir ("KAYDEDİLMEDİ" yazar). Sayfa yenilenirse kaybolur; kalıcı olması için "Hizalamayı kaydet".
- **Çubuktaki ×:** hizalamayı bitirir (Elle hizala aracı ve Çoklu harita paneli kapanır, sağ panel normal kipine döner). Üst üste görünümü kapatmaz; kapatmak için çubuktaki listeden "kapalı".

## Tek harita: Origin ve yön (`Q`)
Başka harita açmadan haritayı dünyaya göre taşır ve döndürür. Turuncu işaret yeni (0, 0) noktasıdır (kalın kırmızı yeni +x, yeşil +y); ince kırmızı-yeşil işaret mevcut origin.
- Sol sürükle işareti taşır, Alt+tık işareti tıklanan yere koyar, sağ sürükle x eksenini döndürür (Shift: ince), `Q`/`W` ve Alt+tekerlek 0.5°. Sağ panelde sayıyla da girilir. Her adım `Ctrl+Z` ile geri alınır (harita geçmişine dokunmaz).
- **Origin'i uygula** yeni revizyon yazar (kaydedilmemiş değişiklik varken kapalıdır): açı 0 ise pikseller aynen kalır, açı varsa döndürülür; bölgeler, noktalar ve diğer haritalarla hizalamalar da güncellenir. Harita ekranda yerinde kalır. Nav2 için sonra "Etkinleştir".
