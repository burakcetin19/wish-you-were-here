# wish-you-were-here

Havada uçan, suya dalıp yüzen ve kendi gücüyle tekrar havalanan sabit kanatlı aracın (Dipper) SITL simülasyonu.
Otopilot gerçek ArduPlane 4.7.2, 3D ortam Gazebo Harmonic. Araç bir araştırma/gözlem aracı: sonar ve kamera taşır.

![Sudan çıkış](docs/gorev.gif)

Gösteri görevi şöyle ilerler: suda yüzerken başlar, kanatlarını katlayıp batar, hızlanıp sudan çıkar, kanatlarını açar,
30 m'de tur atar, kanatlarını katlayıp dalar, 25 s su altında yüzer, yeniden havalanır, bir tur daha atıp suya döner.
**Kanatlar su altında hep kapalıdır**; yalnız gövde yüzeyi delerken ve yüzeyde açılır.

![Uçuş kaydı](docs/ucus.png)

## Kurulum (Ubuntu 22.04 veya 24.04)

```bash
# Gazebo Harmonic yoksa: https://gazebosim.org/docs/harmonic/install_ubuntu
sudo apt install cmake g++ curl python3-pip libeigen3-dev gz-harmonic
git clone https://github.com/<kullanıcı>/wish-you-were-here.git
cd wish-you-were-here
./scripts/kur.sh
```

`kur.sh` eklentiyi derler ve fizik testlerini koşar. ArduPlane için önce `~/ardupilot_ws/ardupilot` derlemenize bakar;
bulamazsa resmî 4.7.2 SITL ikilisini indirir. Başka bir ikili için `ARDUPLANE=/yol/arduplane` verin.
ROS 2 ve ardupilot_gazebo gerekmez.

## Çalıştırma

```bash
./scripts/calistir.sh                   # 3D pencere, tam görev
./scripts/calistir.sh --gorev kalkis    # yalnız sudan kalkış ve tur
./scripts/calistir.sh --elle            # görevi siz verin (QGroundControl / MAVProxy, tcp:5760)
./scripts/calistir.sh --video           # takip kamerasını kayit/son/dipper.mp4 olarak kaydet
./scripts/calistir.sh --hizli           # Gazebo'suz, yalnız fizik; tam görev 20 saniye kadar sürer
python3 tools/plot_log.py               # son uçuşun grafiği
```

Pencerede ana görünüm, takip kamerası ve alt kamera yan yana durur. Ana görünüm aracı kendiliğinden izler.
Uzaktan izlemek için takibi bırakın: `gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req 'data: ""'`

Denenecek seçenekler:

```bash
./scripts/calistir.sh --derinlik 4 --yuzme 30        # daha derin, daha uzun
./scripts/calistir.sh --gps-kes                      # su altında GPS yok (gerçekte de olmaz)
./scripts/calistir.sh --ruzgar 220                   # rüzgâr 220 dereceden geliyor: ilk kalkışı ona karşı yap
```

Rüzgâr, akıntı, dalga ve itki değerleri `models/dipper/tuning.params` içindedir. Değiştirince yeniden derlemek gerekmez.
Rüzgâr verirseniz ilk kalkış için `--ruzgar` ile yönünü de söyleyin. Sonraki çıkışlarda araç rüzgârı kendi ölçer ve su altında ona döner.

## Nasıl çalışıyor

| Parça | Görev |
|---|---|
| `src/dipper_core.hpp` | Fizik: dilim dilim kanat ve gövde kuvvetleri (hava + su), kaldırma, ek kütle, suya çarpma, pervaneler, kanat katlanınca değişen ağırlık merkezi |
| `src/DipperPlugin.cpp` | Bu fiziği Gazebo'daki araca uygular, eklemleri ve takip kamerasını oynatır |
| `src/ardupilot_json.hpp` | ArduPilot'un JSON SITL protokolü (UDP 9002, kilitli adım) |
| `ardupilot/scripts/dipper_su.lua` | Dalış, yüzme ve çıkış durum makinesi. **Otopilotun içinde** çalışır |
| `ardupilot/dipper.param` | Araç ayarları |
| `tools/video_kurgu.py` | Videoya evre ve ölçüm yazılarını ekler (`--video` kendisi çağırır) |
| `scripts/gorev.py` | Görevi yükler, arm eder, izler |
| `tools/generate_model.py` | 3D modeli, kütleyi ve ataleti CAD ölçülerinden üretir |

Su geçişleri görevde `NAV_SCRIPT_TIME` maddesidir: 1 = sudan kalk, 2 = dal-yüz-çık, 3 = dal ve yüzeyde bitir.
Betiğin `DIP_` ile başlayan ayarları yer istasyonundan değiştirilebilir.

Kanallar: 1 kanatçık, 2 sol kuyruk, 3 hava motoru, 4 sağ kuyruk, 5 dümen, 6 kanat katlama, 7 su motoru.

## Ne sınandı

Rastgele koşul: ±5 m/s rüzgâr (her eksende), ±0,3 m/s akıntı, 20 cm'ye kadar dalga genliği, itkide ±%8 sapma.

| Tam görev, Gazebo'suz hızlı fizik, su altında GPS yok | Biten görev | Uyarısız | Kanat su altında hep kapalı |
|---|---|---|---|
| Ayar yapılırken kullanılan 21 koşul | 21/21 | 20/21 | 21/21 |
| Görülmemiş 24 koşul | 24/24 | 22/24 | 22/24 |
| Aynı 24 koşul, tekrar | 24/24 | 22/24 | 22/24 |
| Aynı 24 koşul, CAD'deki sabit nozulla | 21/24 | 15/24 | 19/24 |

Uyarılı görevlerde araç çıkıştan 1-3 s sonra yana yatıp suya geri düştü ve ikinci denemede çıktı. Yaklaşık 12 görevde bir
oluyor, tekrarda başka koşullara denk geliyor. Simülasyonda araç kırılmaz; kayıttaki yük (100 g'nin üstü) gerçek aracı kırardı.
Kanadın su altında açık göründüğü görevler de bunlardır: araç kanadı açıkken düşmüştür.
Tekrarlamak için: `python3 tests/rastgele_gorev.py --adet 24 --tohum 5000 --gps-kes`

Gazebo'nun içinde son sürüm sudan kalktı, uçtu, daldı, kanatları kapalı yüzdü ve yeniden havalandı. Yukarıdaki görüntü o
uçuştandır. Kayıt ikinci turda kesildi; son dalış ve yüzeyde bitiş Gazebo'da yalnız önceki sürümle görüldü.
Ubuntu 22.04'te ve gerçek ekran kartında henüz denenmedi.

## Simülasyonun tasarım hakkında söyledikleri

Bunlar modelin sonuçlarıdır, ölçüm değil. Yine de gerçek araca geçmeden bakmaya değer:

1. **Kanat katlıyken burun aşağı kaçıyor ve araç zor dönüyor.** Kaldırma merkezi ağırlık merkezinin 18 cm gerisine kayıyor;
   geriye katlanan kanatlar da rüzgâr gülü gibi davranıyor. Burnu 45 dereceye kaldırmak birkaç metre derinlik, dalıştan
   toparlanmak 5-6 m istiyor. **En az 10-12 m derin su gerekir.** Bunun için modele CAD'de olmayan bir parça eklendi: su motoru
   kuyrukla birlikte 25 derece yönleniyor. Kuyrukla arasındaki boşluk CAD'de denetlenmedi. CAD'deki hâle dönmek için
   `tuning.params` içinde `nozzle_max_deg 0` yazın; sonucu yukarıdaki tabloda. Ağırlığı geri, hacmi öne almak da işe yarar.
2. **Çıkışta pervane torku yatış kumandasını zorluyor.** 5 m/s'nin altında tek pervane 2,2-2,5 N·m tork verir ve araç
   50-60 dereceye kadar yatar. Geri düşmelerin nedeni bu. Ters dönen çift pervane kökten çözer.
3. **Çıkış rüzgâra karşı olmalı.** Arkadan 5 m/s rüzgârda kanat tutmuyor ve araç geri düşüyor.
4. **Suya giriş çok sert.** Rüzgârsız görevde yaklaşık 21 g, denenen koşullarda 17-44 g (10 ms ortalaması). Hızla artıyor;
   burnun uçuş yolundan 4-8 derece sapması tepe yükü iki katına çıkarıyor. Betik bu yüzden yavaş, alçak ve hizalı girer.
   Kanat kökü ve katlama mekanizması buna göre hesaplanmalı.
5. **Su altında yavaş.** Tam gaz, katlı kanatla 2,3 m/s; Dipper prototipi 3 m/s'ye ulaşmış.

## Sınırlar

- Kütle ve geometri CAD'den gelir. İtki, sürükleme ve servo hızları **tahmindir** (`tuning.params`). Ölçtükçe güncelleyin.
- Hava pervanesinin kısmen sudayken davranışı, su sıçraması, sızdırmazlık ve kanat esnemesi modellenmedi.
- Su altında irtifa, SITL'in barometresinden gelir. Gerçek araçta su basınç sensörü gerekir.
- Görev bittikten sonra motorsuz yüzen araç, arkadan 6 m/s rüzgâr ve dalgada devrilebiliyor.
- Deniz tabanına çarpmak hasar vermez, araç yalnızca durur. Taban 12 m'dedir.
- Su yüzeyi yalnız görüntüdür; dalga yüksekliği fizikte vardır ama ekranda görünmez.
- Gazebo'daki takip ve alt kamera ekran kartı ister. Yavaşsa `--ekransiz` veya `--hizli` kullanın.

Referans: Rockenbauer ve ark., *Dipper: A Dynamically Transitioning Aerial-Aquatic Unmanned Vehicle*, RSS 2021
([makale](https://roboticsproceedings.org/rss17/p048.html)).
