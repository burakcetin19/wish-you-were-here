# wish-you-were-here

Havada uçan, suya dalıp yüzen ve kendi gücüyle tekrar havalanan sabit kanatlı aracın (Dipper) SITL simülasyonu.
Otopilot gerçek ArduPlane 4.7.2, 3D ortam Gazebo Harmonic. Araç bir araştırma/gözlem aracı: sonar ve kamera taşır.

![Sudan çıkış](docs/gorev.gif)

Gösteri görevi şöyle ilerler: suda yüzerken başlar, batıp hızlanır, dik çıkar, kanatlarını açar, 30 m'de tur atar,
kanatlarını katlayıp dalar, 2,5 m derinlikte 15 s yüzer, yeniden havalanır, bir tur daha atıp suya döner.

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
./scripts/calistir.sh --param DIP_CIKIS_ACI=60       # çıkış açısını değiştir
```

Rüzgâr, akıntı, dalga ve itki değerleri `models/dipper/tuning.params` içindedir. Değiştirince yeniden derlemek gerekmez.

## Nasıl çalışıyor

| Parça | Görev |
|---|---|
| `src/dipper_core.hpp` | Fizik: dilim dilim kanat ve gövde kuvvetleri (hava + su), kaldırma, ek kütle, suya çarpma, pervaneler, kanat katlanınca değişen ağırlık merkezi |
| `src/DipperPlugin.cpp` | Bu fiziği Gazebo'daki araca uygular, eklemleri ve takip kamerasını oynatır |
| `src/ardupilot_json.hpp` | ArduPilot'un JSON SITL protokolü (UDP 9002, kilitli adım) |
| `ardupilot/scripts/dipper_su.lua` | Dalış, yüzme ve çıkış durum makinesi. **Otopilotun içinde** çalışır |
| `ardupilot/dipper.param` | Araç ayarları |
| `scripts/gorev.py` | Görevi yükler, arm eder, izler |
| `tools/generate_model.py` | 3D modeli, kütleyi ve ataleti CAD ölçülerinden üretir |

Su geçişleri görevde `NAV_SCRIPT_TIME` maddesidir: 1 = sudan kalk, 2 = dal-yüz-çık, 3 = dal ve yüzeyde bitir.
Betiğin `DIP_` ile başlayan ayarları yer istasyonundan değiştirilebilir.

Kanallar: 1 kanatçık, 2 sol kuyruk, 3 hava motoru, 4 sağ kuyruk, 5 dümen, 6 kanat katlama, 7 su motoru.

## Ne sınandı

Rastgele koşul: ±5 m/s rüzgâr (her eksende), ±0,3 m/s akıntı, 20 cm'ye kadar dalga genliği, itkide ±%8 sapma.

| Sınav (tam görev, Gazebo'suz hızlı fizik) | Biten görev | Uyarısız |
|---|---|---|
| Ayar yapılırken kullanılan 12 koşul | 12/12 | 12/12 |
| Görülmemiş 12 koşul, su altında GPS yok | 12/12 | 10/12 |
| Görülmemiş 9 koşul daha | 9/9 | 8/9 |

Uyarılı üç görevde güçlü yan rüzgâr aracı çıkıştan hemen sonra suya düşürdü; betik yeniden hizalanıp ikinci denemede çıktı.
Tekrarlamak için: `python3 tests/rastgele_gorev.py --adet 12 --tohum 500 --gps-kes`

@GAZEBO@

## Simülasyonun tasarım hakkında söyledikleri

Bunlar modelin sonuçlarıdır, ölçüm değil. Yine de gerçek araca geçmeden bakmaya değer:

1. **Asılıyken pervane torku yatış kumandasından güçlü.** 5 m/s'nin altında tek pervane 2,2 N·m tork verir; kanatçık ve
   kuyruk birlikte bunu karşılayamaz. Betik bu yüzden dikeyde beklemez, burnu hızla indirip hız kazanır. En çok sorun çıkaran
   konu buydu; ters dönen çift pervane kökten çözer.
2. **Kanat katlıyken burun aşağı kaçıyor.** Kaldırma merkezi ağırlık merkezinin 18 cm gerisinde kalıyor. Düşük hızda kuyruk
   bunu yenemiyor ve araç dibe gidiyor. Betik su altında kanadı büyük ölçüde açarak (%20 katlama) dengeler; ağırlığı geriye almak veya buruna hacim eklemek daha iyi olur.
3. **Suya giriş sert.** 16 m/s ve 55° ile girişte tepe ivme yaklaşık 12,6 g. Kanat kökü ve katlama mekanizması buna göre hesaplanmalı.
4. **Su altında yavaş.** Tam gaz, katlı kanatla 2,3 m/s; Dipper prototipi 3 m/s'ye ulaşmış.

## Sınırlar

- Kütle ve geometri CAD'den gelir. İtki, sürükleme ve servo hızları **tahmindir** (`tuning.params`). Ölçtükçe güncelleyin.
- Hava pervanesinin kısmen sudayken davranışı, su sıçraması, sızdırmazlık ve kanat esnemesi modellenmedi.
- Su altında irtifa, SITL'in barometresinden gelir. Gerçek araçta su basınç sensörü gerekir.
- Su yüzeyi yalnız görüntüdür; dalga yüksekliği fizikte vardır ama ekranda görünmez.
- Gazebo'daki takip ve alt kamera ekran kartı ister. Yavaşsa `--ekransiz` veya `--hizli` kullanın.

Referans: Rockenbauer ve ark., *Dipper: A Dynamically Transitioning Aerial-Aquatic Unmanned Vehicle*, RSS 2021
([makale](https://roboticsproceedings.org/rss17/p048.html)).
