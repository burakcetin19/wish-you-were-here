# wish-you-were-here

Havada uçan, suya dalıp yüzen, sonra kendi gücüyle yeniden havalanan bir sabit kanatlı aracın simülasyonu. Aracın adı Dipper.
Dalışı, yüzmeyi ve sudan çıkışı ROS 2 node'ları yönetiyor; havadaki rotayı gerçek ArduPlane 4.7.2 uçuruyor. 3D ortam Gazebo Harmonic,
hareketin tamamı aşağıda anlatılan denklemlerden çıkıyor. Hepsi tek komutla açılıyor:

```bash
ros2 launch dipper_ros dipper.launch.py
```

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

**Yavaş su, hızlı havadan güçlüdür.** Kuvveti $\tfrac12\rho V^2$ belirler: 18 m/s havada 198 Pa, 2,8 m/s suda 3920 Pa. Kuyruk suda bu yüzden küçücük bir hareketle çok iş yapar.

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

### 7. Katlı kanat suda nasıl çalışır?

Kanat geriye katlanınca akım kanadın genişliğini değil **boyunu** kat eder. Kanadın ön ucu duran suya rastlar ve onu yana iter;
arkadaki dilimler ise zaten hareketlenmiş suyun içinden geçer. $m'$ dilimin birim boyuna düşen ek kütle, $U$ boyuna hız, $w$ yüzeye dik hız:

```math
F_i = -\,U\,\left(m'_i\, w_i - m'_{i-1}\, w_{i-1}\right)
```

Düz giderken yalnız ilk dilimde kuvvet kalır, bu da ince kanat teorisinin bilinen sonucudur: kanat başına $L = \tfrac{\pi}{4}\rho\, c^2 V^2 \alpha$.
Kuvvet öne, ağırlık merkezinin yakınına bindiği için burnu kaldırmayı kolaylaştırır. Araç dönerken aynı formül, dönmeyi yavaşlatan bir sönüm verir.

### 8. Pervaneler

Araçta iki motor var, biri havada biri suda çalışır. İtki gazla artar, araç hızlandıkça düşer. $u$ gaz (0-1), $V_0$ itkinin sıfırlandığı hız:

```math
T = T_{max}\, u \left(u - \frac{V}{V_0}\right)
```

| | $T_{max}$ | $V_0$ |
|---|---|---|
| Hava pervanesi | 82 N | 38 m/s |
| Su pervanesi | 60 N | 8 m/s |

Hava pervanesi gövdeyi ters yöne 2,5 N·m'ye varan bir torkla döndürmek ister. Havada hız varken kanatçık bunu kolayca yener. Sudan yeni çıkan yavaş araç ise yenemez ve 50-65 derece yana yatar.

### 9. Kontrol

`/dipper/gecis_kontrol` node'u saniyede 50 kez "burun nereye bakmalı" ile "nereye bakıyor" arasındaki farka bakar. $e$ açı farkı, $\omega$ dönme hızı:

```math
\delta = K_d\,(K_p\, e - \omega) + K_i \int e\, dt
```

İlk terim hedefe götürür, $\omega$ aşmayı önler, integral kalıcı hatayı (yukarıdaki 12,5 N·m gibi) siler. İntegral yalnız yunuslamada kullanılır.
Açı farkları Euler açılarıyla değil yön vektörleriyle ölçülür, çünkü araç dik tırmanırken Euler açıları tanımsızlaşır.

Derinlik için hedef yunuslama, derinlik hatası $e_z$ ve düşey hız $\dot z$ ile bulunur:

```math
\theta_{hedef} = 10\,e_z - 14\,\dot{z} + 2\int e_z\, dt \qquad \text{(derece, dar bir aralıkta sınırlı)}
```

Kod: [`gecis.py`](ros2/dipper_ros/dipper_ros/gecis.py). ROS'a bağlı değildir, tek başına okunup sınanabilir.

### El hesabı ile simülasyon tutuyor mu?

Yukarıdaki formülleri kâğıt üstünde çözüp tam bir görevin kaydıyla karşılaştırınca:

| | El hesabı | Uçuş kaydı |
|---|---|---|
| Yüzerken batık oran | %87,2 | %87,2 |
| 18 m/s düz uçuşta hücum açısı | 4,08° | 4,08° |
| 2,60 m/s'de su motorunun tam gaz itkisi | 40,5 N | 39,6 N |

Kendi uçuşunuz için: `python3 tools/el_hesabi.py`

Bu tablo **denklemlerin koda doğru geçtiğini** gösterir, gerçeğe uyduğunu değil. Ona bir sonraki tablo bakıyor.

### Su fiziği ne kadar gerçekçi?

Model, kendi formüllerinden bağımsız hesaplarla ve gerçek Dipper'ın yayımlanmış ölçümleriyle karşılaştırıldı:

| | Model | Karşılaştırılan | |
|---|---|---|---|
| Tam gaz su altı hızı | 2,8 m/s | Dipper prototipi: 3 m/s (ölçüm; itkisi aynı, araç 3,1 kg) | yakın |
| 2 m/s'de sürükleme, kanat katlı | 19,7 N | Pürüzsüz yüzey sürtünmesi (ITTC-57): 13,7 N | makul; üstü çıkıntı ve pürüz payı |
| Katlı kanadın boyuna taşıması, 1° ve 2 m/s | 7,1 N | İnce kanat teorisi: 7,1 N | tutuyor |
| Yarım küre burnun suya çarpma katsayısı | 0,93-1,02 | Teori: yaklaşık 1 | tutuyor |
| Hesap adımı yarıya inince dalış derinliği | 2,95 → 2,96 m | Aynı kalmalı | tutuyor |

Tekrarlamak için: `./build/test_physics models/dipper`. Bu karşılaştırma modelde iki hata buldu ve ikisi de düzeltildi:
gövde direnci yaklaşık üç kat fazlaydı, katlı kanadın boyuna taşıması ise hiç yoktu. Eski modelde araç 2,3 m/s ile yüzüyordu.

**Hâlâ bilinmeyenler:** pervanede kabarcıklanma (kavitasyon), kuyruğun katlı kanadın izinde ne kadar güç kaybettiği, gerçek itki.
Bunları ancak havuz deneyi söyler. En ucuz başlangıç, aracı suda el kantarıyla sabit hızda çekip direncini okumaktır; sonucu `tuning.params`
içindeki `cda_body` değerine yazarsınız.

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
    CIKIS --> BATIR: çıkamadı ya da geri düştü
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

```mermaid
flowchart LR
    subgraph ROS2["ROS 2"]
        G["<b>gorev</b><br/>rota, arm, sıra"]
        K["<b>gecis_kontrol</b><br/>dalış, yüzme, çıkış, 50 Hz"]
        M["<b>mavros</b>"]
    end
    AP["<b>ArduPlane 4.7.2 SITL</b><br/>sensör birleştirme, havada rota uçuşu<br/>dipper_su.lua: servo geçidi ve yedek"]
    GZ["<b>Gazebo Harmonic</b><br/>DipperPlugin: fizik, 1000 Hz<br/>3D görüntü ve kameralar"]
    G -- "geçiş isteği" --> K
    G <--> M
    K <-- "tutum / servo" --> M
    M <-- "MAVLink" --> AP
    AP <-- "sensörler / servolar" --> GZ
```

Görev iki kişi arasında bölünmüş gibi düşünülebilir. Havada düz uçuş ve dönüşler ArduPlane'in işidir, çünkü bunu zaten iyi yapar. Suya giriş, su altı ve
sudan çıkış ArduPlane'in bilmediği işlerdir; onları `gecis_kontrol` üstlenir. Bu sırada yedi servonun komutu doğrudan ROS 2'den gelir.

Gazebo ile ArduPlane UDP 9002 üzerinden kilitli adımla ilerler: biri hesabını bitirmeden öteki devam etmez.

### ROS 2 node yapısı

Yuvarlak kutular node, köşeli kutular topic ya da servis, altıgen action.

```mermaid
flowchart LR
    AP["<b>ArduPlane</b>"]:::dis
    GZ["<b>Gazebo</b>"]:::dis
    MAV(["/mavros"]):::rosnode
    GOR(["/dipper/gorev"]):::rosnode
    KON(["/dipper/gecis_kontrol"]):::rosnode
    DUR(["/dipper/durum"]):::rosnode
    KOP(["/dipper/kopru"]):::rosnode
    ACT{{"/dipper/gecis"}}:::aksiyon
    O["/mavros/imu/data<br/>/mavros/global_position/rel_alt<br/>/mavros/vfr_hud<br/>/mavros/wind_estimation"]
    RC["/mavros/rc/override"]
    SRV["/mavros/mission/push<br/>/mavros/set_mode<br/>/mavros/cmd/arming"]
    E["/dipper/evre<br/>/dipper/olay"]
    D["/dipper/derinlik<br/>/dipper/su_altinda<br/>/dipper/kanat_katlama ..."]
    C["/clock<br/>/dipper/takip_kamerasi<br/>/dipper/alt_kamera"]
    GOR --> ACT --> KON
    MAV --> O --> KON --> RC --> MAV
    GOR --> SRV --> MAV
    KON --> E
    MAV --> DUR --> D
    GZ --> KOP --> C
    MAV <-- "tcp 5760" --> AP
    classDef rosnode fill:#257de0,color:#fff,stroke:#1757ac
    classDef aksiyon fill:#fff,color:#222,stroke:#257de0
    classDef dis fill:#e4e7eb,color:#222,stroke:#9aa2ab
```

| Node | Ne yapar |
|---|---|
| [`/dipper/gorev`](ros2/dipper_ros/dipper_ros/gorev_node.py) | Rotayı yükler, aracı arm eder, uçuş bacaklarını ArduPlane'e, geçişleri `gecis_kontrol`'e verir |
| [`/dipper/gecis_kontrol`](ros2/dipper_ros/dipper_ros/gecis_node.py) | Kontrol döngüsü. Her tutum mesajında yukarıdaki kontrol denklemlerini çözer, servo komutu yollar |
| [`/dipper/durum`](ros2/dipper_ros/dipper_ros/durum_node.py) | Otopilot verisini derinlik, kanat ve motor topic'lerine çevirir |
| `/dipper/kopru` | Gazebo saatini ve kameralarını ROS 2'ye taşır (`ros_gz_bridge`) |
| `/mavros` | MAVLink'i ROS 2'ye çevirir (hazır paket) |

| Topic / action | Tip | Anlamı |
|---|---|---|
| `/dipper/gecis` | [`dipper_msgs/action/Gecis`](ros2/dipper_msgs/action/Gecis.action) | 1 = sudan kalk, 2 = dal-yüz-çık, 3 = dal ve yüzeyde bitir. İptal edilirse araç yüzeye çıkar |
| `/dipper/evre` | `std_msgs/String` | Yukarıdaki evre adlarından biri; ayrıca başta `BEKLE`, sonda `BITTI` |
| `/dipper/olay` | `std_msgs/String` | Okunur olay günlüğü; sorunlar `UYARI` ile başlar |
| `/dipper/derinlik` | `std_msgs/Float64` | m, su altında pozitif |
| `/dipper/su_altinda` | `std_msgs/Bool` | Dalgada titremesin diye 0,3 m'de girer, 0,1 m'de çıkar |
| `/dipper/kanat_katlama` | `std_msgs/Float64` | 0 açık, 1 katlı (komut, ölçüm değil) |
| `/dipper/hava_motoru`, `/dipper/su_motoru` | `std_msgs/Float64` | Gaz komutu, 0-1 |
| `/dipper/takip_kamerasi`, `/dipper/alt_kamera` | `sensor_msgs/Image` | 640×480 görüntü |

**ROS 2 koparsa ne olur?** Node her komutla birlikte değişen bir sayaç yollar. Sayaç 0,3 s durursa otopilottaki `dipper_su.lua` kontrolü alır: araç
sudaysa yüzeye çıkarıp bekletir, havadaysa uçurmaya çalışır. Gerçek araçta bu yedek şarttır. ROS 2 bilgisayarı da aracın **içinde** olmalıdır,
çünkü su altında telsiz çalışmaz.

### Dosyalar

| Dosya | Görev |
|---|---|
| `src/dipper_core.hpp` | Matematik bölümündeki fizik. Gazebo'dan bağımsızdır |
| `src/DipperPlugin.cpp` | Bu fiziği Gazebo'daki araca uygular |
| `src/ardupilot_json.hpp` | ArduPilot'un JSON SITL protokolü |
| `ros2/dipper_ros` | ROS 2 node'ları, launch dosyası ve ayarlar (`config/gecis.yaml`) |
| `ros2/dipper_msgs` | Geçiş action'ının tanımı |
| `ardupilot/scripts/dipper_su.lua` | ROS 2 komutlarını servolara geçirir; ROS 2 yokken ya da koparsa aynı kontrolü kendisi yapar |
| `ardupilot/dipper.param` | ArduPlane ayarları |
| `models/dipper/tuning.params` | İtki, sürükleme, rüzgâr, dalga. Değiştirince derlemek gerekmez |
| `tools/generate_model.py` | 3D modeli, kütleyi ve ataleti CAD ölçülerinden üretir |
| `tools/el_hesabi.py` | Bu sayfadaki hesaplar ve şekiller |

## Artılar ve eksiler

**Artılar**

- Havadan suya ve sudan havaya geçiş tek bir modelde, kesintisiz hesaplanır.
- Kontrol ayrı bir ROS 2 node'unda: Python'dadır, değişiklik birkaç saniyede denenir; kendi node'unuz action ile dalış isteyebilir.
- Otopilot taklit değil, gerçek ArduPlane. ROS 2 koparsa otopilottaki yedek kontrol devreye girer.
- Su altında GPS'in kesilmesi, rüzgâr, akıntı ve dalga denenebilir.
- Gazebo'suz, ROS 2'siz hızlı mod tam görevi 20 saniye kadar kısa sürede bitirir, yüzlerce koşul denenebilir.
- Formüller açık ve el hesabıyla karşılaştırılabilir.

**Eksiler**

- ROS 2 döngüsü 50 Hz ve gerçek zamanlıdır, otopilotun içindeki 100 Hz'lik kontrolden biraz daha gecikmelidir. Tam sudan çıkarken koparsa yedek, aracı suya düşmekten kurtaramayabilir.
- İtki, sürükleme ve servo hızları **tahmin**. Su altı hızı gerçek Dipper'ın yayımlanmış ölçümüne yakın, ama bu araçla havuz deneyi yapılmadı.
- Kuvvetler dilim formülleriyle bulunur, akışkan çözülmez (CFD yok). Sıçrama, hava kabarcığı, kavitasyon ve kanat, gövde, kuyruk arasındaki etkileşim modelde yok.
- Kanat esnemesi, sızdırmazlık ve kırılma yok. Araç gerçekte parçalanacağı bir çarpmadan sonra simülasyonda yoluna devam eder.
- Kalkış her koşulda ilk denemede olmuyor. Yedek kontrolle uçulan 48 rüzgârlı görevin 2'sinde araç suya geri düştü, ikisinde de yeniden çıktı.
- Su altında derinlik SITL'in barometresinden gelir. Gerçek araca su basınç sensörü takmak gerekir.
- Su yüzeyi yalnız görüntüdür: dalga fizikte vardır, ekranda görünmez.

## Kurulum (Ubuntu 22.04 veya 24.04)

```bash
# Gazebo Harmonic yoksa: https://gazebosim.org/docs/harmonic/install_ubuntu
sudo apt install cmake g++ curl python3-pip libeigen3-dev gz-harmonic

# ROS 2 paketleri. Humble (Ubuntu 22.04):
sudo apt install ros-humble-mavros ros-humble-mavros-extras ros-humble-ros-gzharmonic python3-colcon-common-extensions
# Jazzy (Ubuntu 24.04):
sudo apt install ros-jazzy-mavros ros-jazzy-mavros-extras ros-jazzy-ros-gz-bridge python3-colcon-common-extensions
sudo bash /opt/ros/$ROS_DISTRO/lib/mavros/install_geographiclib_datasets.sh   # yalnız bir kez

git clone https://github.com/burakcetin19/wish-you-were-here.git
cd wish-you-were-here
./scripts/kur.sh
```

`kur.sh` Gazebo eklentisini ve ROS 2 node'larını derler, fizik testlerini koşar. ArduPlane için önce `~/ardupilot_ws/ardupilot` derlemenize bakar;
bulamazsa resmî 4.7.2 SITL ikilisini indirir. Başka bir ikili için `ARDUPLANE=/yol/arduplane` verin.

## Çalıştırma

```bash
source ros2/install/setup.bash
ros2 launch dipper_ros dipper.launch.py                     # 3D pencere, tam görev
ros2 launch dipper_ros dipper.launch.py video:=true         # görevi kaydet: kayit/son/dipper.mp4
ros2 launch dipper_ros dipper.launch.py gorev:=kalkis       # yalnız sudan kalkış ve tur
ros2 launch dipper_ros dipper.launch.py derinlik:=4.0 yuzme:=30.0
ros2 launch dipper_ros dipper.launch.py -s                  # bütün seçenekler
```

Uçarken başka bir terminalde:

```bash
ros2 topic echo /dipper/evre
ros2 topic echo /dipper/derinlik
```

Görevi kendiniz yönetmek için `gorev:=yok` ile açın, aracı arm edin ve geçişi elle isteyin:

```bash
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
ros2 action send_goal -f /dipper/gecis dipper_msgs/action/Gecis "{tip: 1, irtifa: 12.0}"
```

ROS 2'siz, otopilotun kendi kontrolüyle:

```bash
./scripts/calistir.sh                   # aynı 3D görev
./scripts/calistir.sh --hizli           # Gazebo'suz, yalnız fizik; tam görev 20 saniye kadar sürer
./scripts/calistir.sh --elle            # görevi siz verin (QGroundControl / MAVProxy, tcp:5760)
python3 tools/plot_log.py               # son uçuşun grafiği
```

Pencerede ana görünüm, takip kamerası ve alt kamera yan yana durur. Ana görünüm aracı kendiliğinden izler.
Uzaktan izlemek için takibi bırakın: `gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: NONE'`

Rüzgâr, akıntı, dalga ve itki değerleri `models/dipper/tuning.params` içindedir. Değiştirince yeniden derlemek gerekmez.
Rüzgâr verirseniz ilk kalkış için yönünü de söyleyin: `ruzgar:=220` rüzgârın 220 dereceden geldiğini anlatır. Sonraki çıkışlarda araç rüzgârı
kendi ölçer ve su altında ona döner.

## Ne sınandı

Rastgele koşul: ±5 m/s rüzgâr (her eksende), ±0,3 m/s akıntı, 20 cm'ye kadar dalga genliği, itkide ±%8 sapma.

**ROS 2 kontrolüyle** (Jazzy, Ubuntu 24.04; Gazebo'suz fizik, gerçek zamanlı, su altında GPS yok):

| Deneme | Sonuç |
|---|---|
| Rastgele koşulda tam görev | 6/6 bitti, hepsi uyarısız |
| Kanat su altında hep kapalı | 6/6 |
| Yüzerken `gecis_kontrol` zorla kapatıldı | Yedek kontrol aracı kanadı kapalı yüzeye çıkardı |
| Sudan yeni çıkmışken zorla kapatıldı | Yedek kontrol devraldı, araç uçmayı sürdürdü (tek deneme) |
| Dalış elle istendi, yüzerken iptal edildi | Araç yüzeye çıktı |

Tam görev Gazebo'da da ROS 2 kontrolüyle uyarısız bitti: iki kalkış, iki dalış, kanat su altında hiç açılmadı, tepe yük 19 g.

Tekrarlamak için: `python3 tests/rastgele_gorev.py --adet 6 --paralel 3 --tohum 5000 --ros` ve `python3 tests/ros_kopma.py`

**Otopilottaki yedek kontrolle** (ROS 2'siz):

| Tam görev, Gazebo'suz hızlı fizik, su altında GPS yok | Biten görev | Uyarısız | Kanat su altında hep kapalı |
|---|---|---|---|
| 48 rastgele koşul | 48/48 | 46/48 | 45/48 |
| 12 koşul, gövde direnci 3 kat fazla ve boyuna taşıma yarım | 12/12 | 12/12 | 12/12 |
| 12 koşul, kuyruğun su altındaki kumanda gücü yarıda | 12/12 | 12/12 | 12/12 |
| 12 koşul, CAD'deki sabit nozul | 12/12 | 12/12 | 12/12 |
| 12 koşul, sabit nozul ve yarı güçte kuyruk | 12/12 | 12/12 | 12/12 |

Ortadaki satırlar, su fiziğinde yanılmış olsak bile görevin sürüp sürmediğine bakar. Uyarılı iki görevde araç çıkıştan hemen sonra yana yatıp
suya geri düştü ve ikinci denemede çıktı. Simülasyonda araç kırılmaz; kayıttaki yük (200 g'nin üstü) gerçek aracı kırardı.
Kanadın su altında açık göründüğü üç görevden ikisi bunlar. Üçüncüsünde görev bitmiş, yüzeyde bekleyen araç rüzgârla devrilmişti.
Görev sonunda yüzerken devrilme 48 görevin 5'inde görüldü; hepsinde rüzgâr 4 m/s'nin üstündeydi. İkisinde araç kalkıştan önce de ters
dönmüştü: su altında kendini düzeltti ve yine kalktı.
Tekrarlamak için: `python3 tests/rastgele_gorev.py --adet 24 --tohum 5000 --gps-kes` (ikinci yarı: `--tohum 9000`)

Bu tablo bilgisayar boşken alındı; işlemci doluyken uyarılı görev sayısı artar.

Tam görev Gazebo'da yedek kontrolle de uyarısız bitti; bu deneme su fiziği düzeltilmeden önceki sürümle yapıldı. 3D pencerede yalnız sudan kalkış ve tur sınandı.

**Denenmeyenler:** ROS 2 Humble, Ubuntu 22.04 ve gerçek ekran kartı.

## Tasarım hakkında öğrendiklerimiz

Bunlar modelin sonuçlarıdır, ölçüm değil. Yine de gerçek araca geçmeden bakmaya değer:

1. **Kanat katlıyken burun aşağı kaçıyor.** Kaldırma merkezi ağırlık merkezinin 18 cm gerisine kayıyor. Araç yine de dönebiliyor:
   görevlerde çoğunlukla 5,5-6,5 m'ye iniyor. Çıkışta geri düşen ya da rüzgârla ters dönmüşken başlayan araç ise toparlanmak için 8-12 m'ye iniyor, bu yüzden
   **ilk denemeler için en az 12 m derin su seçin.** Modelde CAD'de olmayan bir parça var: su motoru kuyrukla birlikte 25 derece
   yönleniyor. Eski su fiziğinde gerekliydi, düzeltilmiş fizikte **CAD'deki sabit nozul da yetiyor** (tablo). Yönlenen nozul yalnız
   0,5 m kadar derinlik payı kazandırıyor; havuzda sabit nozulla başlamak daha basit. Denemek için `tuning.params` içinde `nozzle_max_deg 0` yazın.
2. **Çıkışta pervane torku yatış kumandasını zorluyor.** 5 m/s'nin altında tek pervane 2,2-2,5 N·m tork verir ve araç
   50-65 dereceye kadar yatar. Geri düşmelerin nedeni bu. Ters dönen çift pervane kökten çözer.
3. **Çıkış rüzgâra karşı olmalı.** Arkadan 5 m/s rüzgârda kanat tutmuyor ve araç geri düşüyor.
4. **Suya giriş çok sert.** Rüzgârsız görevde yaklaşık 22 g, denenen koşullarda 18-52 g (10 ms ortalaması). Hızla artıyor;
   burnun uçuş yolundan 4-8 derece sapması tepe yükü iki katına çıkarıyor. Betik bu yüzden yavaş, alçak ve hizalı girer.
   Kanat kökü ve katlama mekanizması buna göre hesaplanmalı.
5. **Kanat yüzerken açılmamalı.** 2,8 m/s ile yüzeye gelen araç kanadını hemen açınca su kanadı yakalıyor, araç takla atıp 45 g
   görüyordu. Kontrol artık yüzeyde 1,2 saniye yavaşlıyor, sonra açıyor; açılıştaki yük 5 g'nin altında kalıyor.
6. **Yüzeyde beklerken rüzgâr devirebilir.** 4 m/s'den güçlü rüzgârda, açık kanatla yüzen araç bazen ters dönüyor. Görev bitince çabuk toplayın.

Referans: Rockenbauer ve ark., *Dipper: A Dynamically Transitioning Aerial-Aquatic Unmanned Vehicle*, RSS 2021
([makale](https://roboticsproceedings.org/rss17/p048.html)).
