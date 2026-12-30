# wish-you-were-here

Havada uçan, suya dalıp yüzen, sonra kendi gücüyle yeniden havalanan bir sabit kanatlı aracın simülasyonu. Aracın adı Dipper.
Uçuşu gerçek ArduPlane 4.7.2 yönetiyor, 3D ortam Gazebo Harmonic, hareketin tamamı aşağıda anlatılan denklemlerden çıkıyor.

![Sudan çıkış](docs/gorev.gif)

**Neden zor?** Su, havadan 816 kat yoğun. Uçmak için geniş kanat gerekiyor, suda ise aynı kanat fren oluyor. Bu araç kanatlarını
suya girerken geriye katlıyor, su altında kapalı tutuyor, gövdesi yüzeyi delerken yeniden açıyor.

**Ne işe yarar?** Gerçek araç yapılmadan önce "sudan çıkabilir mi, ne kadar derinlik ister, suya çarpınca kaç g yer" sorularına
sayıyla cevap vermeye. Araç bir araştırma ve gözlem aracıdır, sonar ve kamera taşır.

- [Matematik](#matematik)
- [Bir görevin evreleri](#bir-görevin-evreleri)
- [Yazılım yapısı ve ROS 2](#yazılım-yapısı-ve-ros-2)
- [Artılar ve eksiler](#artılar-ve-eksiler)
- [Kurulum](#kurulum-ubuntu-2204-veya-2404) ve [çalıştırma](#çalıştırma)
- [Ne sınandı](#ne-sınandı)
- [Tasarım hakkında öğrendiklerimiz](#tasarım-hakkında-öğrendiklerimiz)

## Matematik

Araç 23 kanat ve kuyruk dilimine, 16 gövde dilimine bölünür. Saniyede 1000 kez, her dilim için şu üç soru sorulur: suda mı havada mı,
akışkan ona hangi hızla ve açıyla geliyor, bu yüzden ne kadar kuvvet doğuyor? Kuvvetler toplanır, ivme bulunur, konum bir adım ilerler.
Önceden çizilmiş bir yörünge ya da animasyon yok.

Kod: [`src/dipper_core.hpp`](src/dipper_core.hpp). Semboller: $m$ kütle, $g$ yerçekimi, $\rho$ yoğunluk, $V$ hız, $S$ alan, $\alpha$ hücum açısı.

### 1. Ana denklem

Newton'un $F = ma$ yasasının, dönmeyi ve aracın sürüklediği suyu da içeren hâli:

```math
(\mathbf{M} + \mathbf{M}_a)\,\dot{\boldsymbol{\nu}} = \mathbf{F}_{yerçekimi} + \sum_{dilimler}\left(\mathbf{F}_{kaldırma} + \mathbf{F}_{sürükleme} + \mathbf{F}_{yüzdürme} + \mathbf{F}_{çarpma}\right) + \mathbf{F}_{pervane} + \mathbf{F}_{dönme}
```

- $\boldsymbol{\nu}$ altı sayıdır: üç eksende hız, üç eksende dönme hızı.
- $\mathbf{M}$ aracın 6×6 kütle ve atalet matrisi. Kanat katlandıkça değişir, her adımda yeniden hesaplanır.
- $\mathbf{M}_a$ ek kütle: aracın ivmelenirken yanında sürüklediği akışkan (5. madde).
- $\mathbf{F}_{dönme}$ dönen cisimlerde ortaya çıkan Coriolis ve merkezkaç terimleri.

### 2. Suda mı, havada mı?

Her dilimin batık oranı $\beta$, 0 (tamamen havada) ile 1 (tamamen suda) arasındadır. $z$ dilimin, $z_{su}$ yüzeyin yüksekliği, $h$ dilimin düşey boyu:

```math
\beta = \mathrm{sınırla}\left(\frac{z_{su} - z}{h} + \frac{1}{2},\; 0,\; 1\right)
```

Dilimin ıslak kısmı su, kuru kısmı hava yoğunluğuyla hesaplanır. Bu yüzden sudan çıkış tek bir "geçti" anı değildir: önce burun kurtulur,
sonra kanatlar, en son kuyruk. Araç bu sırada iki ortamın kuvvetini birden görür.

### 3. Kaldırma ve sürükleme

```math
L = \tfrac{1}{2}\,\rho V^2 S\, C_L(\alpha) \qquad\qquad D = \tfrac{1}{2}\,\rho V^2 S\, C_D(\alpha)
```

Akım kanada yapışıkken kaldırma açıyla doğru orantılı artar. $AR = 9{,}6$ kanadın narinliği (açıklık/genişlik), $\alpha_0 = -3°$ kaldırmanın sıfır olduğu açı:

```math
C_L = \frac{2\pi \cdot 0{,}92 \cdot AR}{AR + 2}\,(\alpha - \alpha_0) \qquad\qquad C_D = C_{D0} + \frac{C_L^2}{\pi \cdot 0{,}8 \cdot AR}
```

Açı fazla büyüyünce akım kanattan kopar. Model o bölgede düz levha formülüne ($C_L \approx 1{,}05\sin 2\alpha$) yumuşakça geçer:

![Kaldırma ve sürükleme eğrisi](docs/kaldirma.png)

**Örnek.** 6 kg'lık araç 18 m/s ile düz uçarken kaldırma ağırlığa eşittir. Buradan $C_L = 0{,}59$ ve $\alpha = 4{,}1°$ çıkar.
En büyük $C_L$ 1,0 olduğundan araç 13,8 m/s'nin altında havada tutunamaz. Sudan 2 m/s ile çıktığına göre bu hıza çok çabuk
ulaşması gerekir; kalkışın en kritik birkaç saniyesi budur.

**Yavaş su, hızlı havadan güçlüdür.** Kuvveti $\tfrac12\rho V^2$ belirler: 18 m/s havada 198 Pa, 2,3 m/s suda 2645 Pa. Kuyruk suda bu yüzden küçücük bir hareketle çok iş yapar.

### 4. Yüzdürme ve denge

Arşimet: su, taşırılan suyun ağırlığı kadar yukarı iter.

```math
F_{yüzdürme} = \rho_{su}\, g \sum_i \beta_i\, \mathcal{V}_i
```

Araç 5,997 kg, hacmi 6,88 litre. Kendi hâline bırakılınca %87'si suda kalacak biçimde yüzer. Tamamen batıkken su onu 8,7 N ile yukarı iter,
yani motor durursa yüzeye çıkar.

Kuvvetin büyüklüğü kadar yeri de önemli. Ağırlık bir noktadan aşağı çeker, kaldırma başka bir noktadan yukarı iter. Aradaki mesafe burnu döndürür:

```math
\tau = F_{yüzdürme} \cdot \Delta x \cdot \cos\theta
```

![Ağırlık ve kaldırma merkezleri](docs/denge.png)

Kanat katlanınca $\Delta x$ 4,7 cm'den 18,5 cm'ye, burnu aşağı bastıran moment 3,1 N·m'den 12,5 N·m'ye çıkar. **Aracın su altındaki en büyük derdi budur.**
Kanat kapalıyken burnu yukarı kaldırmak metrelerce yol ister, dalış ve çıkış manevraları bu sayıya göre tasarlandı.

### 5. Ek kütle

Suda bir levhayı hızla ittiğinizde yalnız levhayı değil, önündeki suyu da itersiniz. Genişliği $c$, boyu $b$ olan bir dilim için:

```math
m_a = \rho\,\frac{\pi}{4}\,c^2\, b
```

Araç 6 kg'dır, ama kanatlarını düz yüzeylerine dik yönde oynatmak suda 87 kg'lık su taşımak demektir (havada 0,1 kg). Bu yüzden $\mathbf{M}_a$ ana denklemde
sol taraftadır ve kuvvetlerle birlikte çözülür. Sağa yazılıp bir önceki adımdan alınsaydı hesap patlardı.

### 6. Suya çarpma

Dilim suya girerken ek kütlesi bir anda artar. O suyu harekete geçirmek momentum ister, momentumu araç öder:

```math
F_{çarpma} = -\frac{d m_a}{d t}\, v_n
```

$v_n$ yüzeye dik hızdır. Burun uçuş yoluna tam hizalıysa $v_n$ küçük kalır. Hizadan 4-8 derece sapma tepe yükü iki katına çıkarır; otopilot dalışta bu nedenle burnu uçuş yoluna çevirir.

### 7. Pervaneler

Araçta iki motor var, biri havada biri suda çalışır. İtki gazla artar, araç hızlandıkça düşer. $u$ gaz (0-1), $V_0$ itkinin sıfırlandığı hız:

```math
T = T_{max}\, u \left(u - \frac{V}{V_0}\right)
```

| | $T_{max}$ | $V_0$ |
|---|---|---|
| Hava pervanesi | 82 N | 38 m/s |
| Su pervanesi | 60 N | 8 m/s |

Hava pervanesi gövdeyi ters yöne 2,5 N·m'ye varan bir torkla döndürmek ister. Havada hız varken kanatçık bunu kolayca yener. Sudan yeni çıkan yavaş araç ise yenemez ve 50-65 derece yana yatar.

### 8. Kontrol

Otopilot içindeki betik saniyede 100 kez "burun nereye bakmalı" ile "nereye bakıyor" arasındaki farka bakar. $e$ açı farkı, $\omega$ dönme hızı:

```math
\delta = K_d\,(K_p\, e - \omega) + K_i \int e\, dt
```

İlk terim hedefe götürür, $\omega$ aşmayı önler, integral kalıcı hatayı (yukarıdaki 12,5 N·m gibi) siler. İntegral yalnız yunuslamada kullanılır.
Açı farkları Euler açılarıyla değil yön vektörleriyle ölçülür, çünkü araç dik tırmanırken Euler açıları tanımsızlaşır.

Derinlik için hedef yunuslama, derinlik hatası $e_z$ ve düşey hız $\dot z$ ile bulunur:

```math
\theta_{hedef} = 10\,e_z - 14\,\dot{z} + 2\int e_z\, dt \qquad \text{(derece, dar bir aralıkta sınırlı)}
```

### El hesabı ile simülasyon tutuyor mu?

Yukarıdaki formülleri kâğıt üstünde çözüp tam bir görevin kaydıyla karşılaştırınca:

| | El hesabı | Uçuş kaydı |
|---|---|---|
| Yüzerken batık oran | %87,2 | %87,2 |
| 18 m/s düz uçuşta hücum açısı | 4,09° | 4,06° |
| 2,24 m/s'de su motorunun tam gaz itkisi | 43,2 N | 43,5 N |

Kendi uçuşunuz için: `python3 tools/el_hesabi.py`

Bu tablo **denklemlerin koda doğru geçtiğini** gösterir. Gerçek aracın da böyle davranacağını kanıtlamaz: itki ve sürükleme katsayıları henüz ölçülmedi, tahmin.

## Bir görevin evreleri

```mermaid
stateDiagram-v2
    direction TB
    [*] --> BATIR: suda bekliyor
    BATIR --> CIKIS: 5,5 m derinde
    CIKIS --> DEVRIL: 1,5 m yükseklikte
    DEVRIL --> UCUS: 15 m/s üstünde ve düzgün
    UCUS --> DUSUS: dalış noktası
    DUSUS --> YUZ: suya girdikten 1 s sonra
    YUZ --> BATIR: süre doldu
    DUSUS --> YUZER: son dalış
    YUZER --> [*]: yüzeyde
    DEVRIL --> BATIR: geri düştü
    CIKIS --> BATIR: çıkamadı
```

| Evre | Araç ne yapıyor | Kanat |
|---|---|---|
| `BATIR` | Su motoruyla sığ bir açıyla iner, hızlanır | kapalı |
| `CIKIS` | Burnunu kaldırıp yüzeyi deler, hava motoru devreye girer | yüzeyde açılır |
| `DEVRIL` | Tırmanıştan kanat üstünde uçuşa geçer | açık |
| `UCUS` | Kumanda ArduPlane'dedir, rotayı uçar | açık |
| `DUSUS` | Motoru durdurur, burnunu uçuş yoluna çevirip dalar | kapanır |
| `YUZ` | İstenen derinlikte yüzer, bu sırada rüzgâra döner | kapalı |
| `YUZER` | Yüzeye çıkar ve orada kalır | yüzeyde açılır |

Gösteri görevi: sudan kalkış, 30 m'de tur, dalış, 25 s su altı yüzüşü, yeniden kalkış, bir tur daha, dalış ve yüzeyde bitiş.

![Uçuş kaydı](docs/ucus.png)

## Yazılım yapısı ve ROS 2

Üç program birlikte çalışır:

```mermaid
flowchart LR
    GZ["<b>Gazebo Harmonic</b><br/>DipperPlugin: fizik, 1000 Hz<br/>3D görüntü ve kameralar"]
    AP["<b>ArduPlane 4.7.2 SITL</b><br/>sensör birleştirme, uçuş kontrolü<br/>dipper_su.lua: dalış, çıkış, 100 Hz"]
    G["<b>gorev.py</b><br/>görevi yükler ve izler"]
    GZ -- "sensörler" --> AP
    AP -- "servo komutları" --> GZ
    AP <-- "MAVLink" --> G
```

Gazebo ile ArduPlane UDP 9002 üzerinden kilitli adımla ilerler: biri hesabını bitirmeden öteki devam etmez. Bilgisayar yavaşsa simülasyon yavaşlar, sonuç bozulmaz.

### ROS 2 node yapısı

Yuvarlak kutular node, köşeli kutular topic. Soldaki iki kutu yukarıdaki programlardır.

```mermaid
flowchart LR
    AP["<b>ArduPlane</b>"]:::dis
    GZ["<b>Gazebo</b>"]:::dis
    MAV(["/mavros"]):::rosnode
    KOP(["/dipper/kamera_koprusu"]):::rosnode
    DUR(["/dipper/durum"]):::rosnode
    SEN(["sizin node'unuz"]):::sizin
    T1["/mavros/statustext/recv"]
    T2["/mavros/rc/out"]
    T3["/mavros/global_position/rel_alt"]
    C["/dipper/takip_kamerasi<br/>/dipper/alt_kamera"]
    D["/dipper/evre<br/>/dipper/derinlik<br/>/dipper/su_altinda<br/>/dipper/kanat_katlama<br/>/dipper/hava_motoru<br/>/dipper/su_motoru"]
    AP -- "MAVLink<br/>tcp 5762" --> MAV
    MAV --> T1 & T2 & T3 --> DUR --> D --> SEN
    GZ -- "görüntü" --> KOP --> C --> SEN
    classDef rosnode fill:#257de0,color:#fff,stroke:#1757ac
    classDef sizin fill:#fff,color:#222,stroke:#257de0,stroke-dasharray:4
    classDef dis fill:#e4e7eb,color:#222,stroke:#9aa2ab
```

**ROS 2 kontrol döngüsünde değildir.** Dalış ve çıkış, otopilotun içinde çalışır; ROS 2 bağlantısı kopsa da araç görevini sürdürür. Gerçek araçta su altında telsiz
kesileceği için böyle olması gerekir. ROS 2 tarafı izlemek, kaydetmek ve üstüne kendi görüntü işleme veya görev node'unuzu kurmak içindir.

| Node | Ne yapar |
|---|---|
| `/mavros` | MAVLink'i ROS 2'ye çevirir (hazır paket) |
| `/dipper/kamera_koprusu` | Gazebo kameralarını ROS 2'ye taşır (`ros_gz_bridge`) |
| `/dipper/durum` | Otopilot mesajlarından aracın evresini ve su durumunu çıkarır ([kodu](ros2/dipper_ros/dipper_ros/durum_node.py)) |

| Topic | Tip | Anlamı |
|---|---|---|
| `/dipper/evre` | `std_msgs/String` | Yukarıdaki evre adlarından biri; ayrıca başta `BEKLE`, sonda `BITTI` |
| `/dipper/derinlik` | `std_msgs/Float64` | m, su altında pozitif |
| `/dipper/su_altinda` | `std_msgs/Bool` | Dalgada titremesin diye 0,3 m'de girer, 0,1 m'de çıkar |
| `/dipper/kanat_katlama` | `std_msgs/Float64` | 0 açık, 1 katlı (komut, ölçüm değil) |
| `/dipper/hava_motoru`, `/dipper/su_motoru` | `std_msgs/Float64` | Gaz komutu, 0-1 |
| `/dipper/takip_kamerasi`, `/dipper/alt_kamera` | `sensor_msgs/Image` | 640×480 görüntü |

### ROS 2 ile çalıştırma

```bash
# Humble (Ubuntu 22.04). Jazzy için: ros-jazzy-mavros ros-jazzy-ros-gz-bridge
sudo apt install ros-humble-mavros ros-humble-ros-gzharmonic python3-colcon-common-extensions
sudo bash /opt/ros/$ROS_DISTRO/lib/mavros/install_geographiclib_datasets.sh   # yalnız bir kez
cd ros2 && colcon build && source install/setup.bash

# 1. terminal (repo kökünde)             # 2. terminal (ros2 klasöründe)
./scripts/calistir.sh                    ros2 launch dipper_ros dipper.launch.py
```

Üçüncü bir terminalde `ros2 topic echo /dipper/evre` yazınca evrelerin değiştiğini görürsünüz. `--hizli` modda kamera olmadığından `kamera:=false` ekleyin.

### Dosyalar

| Dosya | Görev |
|---|---|
| `src/dipper_core.hpp` | Matematik bölümündeki fizik. Gazebo'dan bağımsızdır |
| `src/DipperPlugin.cpp` | Bu fiziği Gazebo'daki araca uygular |
| `src/ardupilot_json.hpp` | ArduPilot'un JSON SITL protokolü |
| `ardupilot/scripts/dipper_su.lua` | Evreler ve kontrol; otopilotun içinde çalışır |
| `ardupilot/dipper.param` | ArduPlane ayarları |
| `models/dipper/tuning.params` | İtki, sürükleme, rüzgâr, dalga. Değiştirince derlemek gerekmez |
| `tools/generate_model.py` | 3D modeli, kütleyi ve ataleti CAD ölçülerinden üretir |
| `tools/el_hesabi.py` | Bu sayfadaki hesaplar ve şekiller |
| `ros2/dipper_ros` | ROS 2 paketi |

Su geçişleri görevde `NAV_SCRIPT_TIME` maddesidir: 1 = sudan kalk, 2 = dal-yüz-çık, 3 = dal ve yüzeyde bitir.

## Artılar ve eksiler

**Artılar**

- Havadan suya ve sudan havaya geçiş tek bir modelde, kesintisiz hesaplanır.
- Otopilot taklit değil, gerçek ArduPlane. Lua betiği aynı otopilotun gerçek kartında da çalışacak biçimde yazıldı.
- Su altında GPS'in kesilmesi, rüzgâr, akıntı ve dalga denenebilir.
- Gazebo'suz hızlı mod tam görevi 20 saniye kadar kısa sürede bitirir, yüzlerce koşul denenebilir.
- Formüller açık ve el hesabıyla karşılaştırılabilir.

**Eksiler**

- İtki, sürükleme ve servo hızları **tahmin**. Gerçek araçla veya havuz deneyiyle karşılaştırma yapılmadı.
- Kuvvetler dilim formülleriyle bulunur, akışkan çözülmez (CFD yok). Sıçrama, hava kabarcığı, kavitasyon ve kanatla gövdenin birbirini etkilemesi modelde yok.
- Kanat esnemesi, sızdırmazlık ve kırılma yok. Araç gerçekte parçalanacağı bir çarpmadan sonra simülasyonda yoluna devam eder.
- Kalkış her koşulda ilk denemede olmuyor: yaklaşık 12 görevde bir araç suya geri düşüp ikinci denemede çıkıyor.
- Su altında derinlik SITL'in barometresinden gelir. Gerçek araca su basınç sensörü takmak gerekir.
- Su yüzeyi yalnız görüntüdür: dalga fizikte vardır, ekranda görünmez.

## Kurulum (Ubuntu 22.04 veya 24.04)

```bash
# Gazebo Harmonic yoksa: https://gazebosim.org/docs/harmonic/install_ubuntu
sudo apt install cmake g++ curl python3-pip libeigen3-dev gz-harmonic
git clone https://github.com/burakcetin19/wish-you-were-here.git
cd wish-you-were-here
./scripts/kur.sh
```

`kur.sh` eklentiyi derler ve fizik testlerini koşar. ArduPlane için önce `~/ardupilot_ws/ardupilot` derlemenize bakar;
bulamazsa resmî 4.7.2 SITL ikilisini indirir. Başka bir ikili için `ARDUPLANE=/yol/arduplane` verin.
ROS 2 yalnız [ROS 2 bölümündeki](#ros-2-ile-çalıştırma) node'lar için gerekir.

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
Uzaktan izlemek için takibi bırakın: `gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: NONE'`

Denenecek seçenekler:

```bash
./scripts/calistir.sh --derinlik 4 --yuzme 30        # daha derin, daha uzun
./scripts/calistir.sh --gps-kes                      # su altında GPS yok (gerçekte de olmaz)
./scripts/calistir.sh --ruzgar 220                   # rüzgâr 220 dereceden geliyor: ilk kalkışı ona karşı yap
```

Rüzgâr, akıntı, dalga ve itki değerleri `models/dipper/tuning.params` içindedir. Değiştirince yeniden derlemek gerekmez.
Rüzgâr verirseniz ilk kalkış için `--ruzgar` ile yönünü de söyleyin. Sonraki çıkışlarda araç rüzgârı kendi ölçer ve su altında ona döner.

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

Tam görev Gazebo'da da uyarısız bitti: iki kalkış, su altı yüzüşü, son dalış ve yüzeyde bitiş. Kanat su altında hiç açılmadı, suya girişteki
tepe yük 20,5 g oldu. ROS 2 (Jazzy, Ubuntu 24.04) bu uçuşa bağlıydı ve bütün evreleri doğru bildirdi. Kamera köprüsü kısa bir koşuda ayrıca denendi.
3D pencerede yalnız sudan kalkış ve tur sınandı.

**Denenmeyenler:** ROS 2 Humble, Ubuntu 22.04 ve gerçek ekran kartı.

## Tasarım hakkında öğrendiklerimiz

Bunlar modelin sonuçlarıdır, ölçüm değil. Yine de gerçek araca geçmeden bakmaya değer:

1. **Kanat katlıyken burun aşağı kaçıyor ve araç zor dönüyor.** Kaldırma merkezi ağırlık merkezinin 18 cm gerisine kayıyor;
   geriye katlanan kanatlar da rüzgâr gülü gibi davranıyor. Burnu 45 dereceye kaldırmak birkaç metre derinlik, dalıştan
   toparlanmak 5-6 m istiyor. **En az 10-12 m derin su gerekir.** Bunun için modele CAD'de olmayan bir parça eklendi: su motoru
   kuyrukla birlikte 25 derece yönleniyor. Kuyrukla arasındaki boşluk CAD'de denetlenmedi. CAD'deki hâle dönmek için
   `tuning.params` içinde `nozzle_max_deg 0` yazın; sonucu yukarıdaki tabloda. Ağırlığı geri, hacmi öne almak da işe yarar.
2. **Çıkışta pervane torku yatış kumandasını zorluyor.** 5 m/s'nin altında tek pervane 2,2-2,5 N·m tork verir ve araç
   50-65 dereceye kadar yatar. Geri düşmelerin nedeni bu. Ters dönen çift pervane kökten çözer.
3. **Çıkış rüzgâra karşı olmalı.** Arkadan 5 m/s rüzgârda kanat tutmuyor ve araç geri düşüyor.
4. **Suya giriş çok sert.** Rüzgârsız görevde yaklaşık 21 g, denenen koşullarda 17-44 g (10 ms ortalaması). Hızla artıyor;
   burnun uçuş yolundan 4-8 derece sapması tepe yükü iki katına çıkarıyor. Betik bu yüzden yavaş, alçak ve hizalı girer.
   Kanat kökü ve katlama mekanizması buna göre hesaplanmalı.
5. **Su altında yavaş.** Tam gaz, katlı kanatla 2,3 m/s; Dipper prototipi 3 m/s'ye ulaşmış.

Referans: Rockenbauer ve ark., *Dipper: A Dynamically Transitioning Aerial-Aquatic Unmanned Vehicle*, RSS 2021
([makale](https://roboticsproceedings.org/rss17/p048.html)).
