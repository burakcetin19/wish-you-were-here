"""Hava-su geçişinin kontrolü: evreler, tutum ve derinlik kanunları. ROS'a bağlı değildir, tek başına sınanabilir.

Eksenler: dünya NED (kuzey, doğu, aşağı), gövde FRD (ileri, sağ, aşağı). Yükseklik z yukarı pozitif, su yüzeyi 0.
"""
import math
from dataclasses import dataclass, field

DERECE = math.pi / 180
SUDAN_KALK, DAL_YUZ_CIK, DAL_VE_BITIR = 1, 2, 3
BURUN = 0.513  # m, hava pervanesinin gövde merkezine uzaklığı
YAVASLA = 1.2  # s, yüzeyde kanat açılmadan önce motorsuz yavaşlama

VARSAYILAN = {
    'cikis_aci': 75.0,      # derece, su altında çıkış yunuslaması
    'hava_aci': 65.0,       # derece, su üstüne çıkar çıkmaz hedef yunuslama
    'dalis_aci': 45.0,      # derece, havadan dalışta en çok burun aşağı
    'yuzme_gaz': 0.9,       # 0..1
    'kosu_derinligi': 5.5,  # m, çıkıştan önce inilecek derinlik
    'devir_irtifa': 1.5,    # m, dikeyden yatmaya başlanan yükseklik
    'acma_irtifa': -0.2,    # m, kanat açmanın başladığı yükseklik (gövdenin önü dışarıda)
    'giris_yetki': 0.15,    # 0..1, suya giriş anındaki kuyruk yetkisi
    'hava_yatis': 0.7,      # 0..1, çıkışta kuyruğun yatışa ayırabileceği pay
    'deneme': 2,            # çıkış en çok kaç kez denensin
    'ruzgara_don': True,    # su altında rüzgâra dön
}


def sinirla(v, a, b):
    return max(a, min(b, v))


def aci_sar(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Olcum:
    t: float            # s
    z: float            # m, su yüzeyine göre yükseklik
    R: tuple            # 3x3, gövde FRD -> dünya NED (satırlar)
    jiro: tuple         # rad/s, FRD
    hava_hizi: float = 0.0
    yer_hizi: float = 0.0
    tirmanma: float = 0.0
    ruzgar: tuple = None  # (rüzgârın geldiği yön rad, hız m/s)

    def govdeye(self, v):
        return tuple(sum(self.R[i][k] * v[i] for i in range(3)) for k in range(3))

    @property
    def yunuslama(self):
        return math.asin(sinirla(-self.R[2][0], -1, 1)) / DERECE

    @property
    def yon(self):
        return math.atan2(self.R[1][0], self.R[0][0])


@dataclass
class Komut:
    """-1..1 yüzeyler; 0..1 motorlar ve kanat (1 = katlı)."""
    kanatcik: float = 0.0
    sol_kuyruk: float = 0.0
    hava_motoru: float = 0.0
    sag_kuyruk: float = 0.0
    dumen: float = 0.0
    kanat: float = 0.0
    su_motoru: float = 0.0

    def pwm(self):
        y = [round(1500 + 500 * sinirla(v, -1, 1)) for v in (self.kanatcik, self.sol_kuyruk, self.sag_kuyruk, self.dumen)]
        m = [round(1000 + 1000 * sinirla(v, 0, 1)) for v in (self.hava_motoru, self.kanat, self.su_motoru)]
        return [y[0], y[1], m[0], y[2], y[3], m[1], m[2]]  # servo 1..7


@dataclass
class GecisKontrol:
    ayar: dict = field(default_factory=lambda: dict(VARSAYILAN))
    olay: callable = print      # (metin) evre değişimleri
    evre: str = 'BEKLE'
    sonuc: tuple = None         # (basarili, aciklama); geçiş bitince dolar

    def basla(self, tip, m, derinlik=3.0, sure=20.0, irtifa=12.0, ruzgar_yonu=0.0):
        self.tip, self.hedef_z, self.yuzme_suresi, self.irtifa, self.ruzgar_yonu = tip, derinlik, sure, irtifa, ruzgar_yonu
        self.k, self.sonuc = Komut(), None
        self.bas_yon, self.int_p, self.deneme = m.yon, 0.0, 0
        self.t_once, self.islak_t, self.ciktim, self.z_tepe = m.t, None, False, m.z
        if tip == SUDAN_KALK:
            self._gec('BATIR', 'sudan kalkis: once dal', m)
        else:
            self._gec('DUSUS', 'dalis: kanat katla, motor dur', m)

    def adim(self, m):
        """Yeni ölçümle bir adım; servo komutunu döndürür."""
        self.dt = sinirla(m.t - self.t_once, 0.0, 0.1)
        self.t_once = m.t
        self.k = Komut(kanat=self.k.kanat)
        getattr(self, '_' + self.evre.lower())(m, m.t - self.evre_t)
        return self.k

    def vazgec(self, m):
        """İptal: sudaysa yüzeye çık, havadaysa kontrolü ArduPlane'e bırak."""
        if m.z < 1.0:
            self._gec('YUZER', 'iptal: yuzeye cik', m)
        else:
            self._bitir(False, 'iptal', m)

    # --- yardımcılar
    def _gec(self, yeni, mesaj, m):
        self.evre, self.evre_t = yeni, m.t
        self.int_z, self.yuzey_t, self.hiz_z, self.z_once = 0.0, None, None, m.z
        self.olay(mesaj)

    def _bitir(self, basarili, mesaj, m):
        self.olay(mesaj)
        self.evre, self.evre_t, self.sonuc = 'TUT', m.t, (basarili, mesaj)

    def _kumanda(self, e, a, r, kuyruk_yatis=0.6):
        # e: + burun yukarı, a: + sağa yatış, r: + burun sağa. İki kuyruk hem yunuslama hem yatış verir, yatış önceliklidir.
        self.k.kanatcik = sinirla(a, -1, 1)
        a = sinirla(a, -kuyruk_yatis, kuyruk_yatis)
        e = sinirla(e, -1 + abs(a), 1 - abs(a))
        self.k.sol_kuyruk, self.k.sag_kuyruk, self.k.dumen = -e + a, -e - a, sinirla(r, -1, 1)

    def _tutum(self, m, hedef, yetki, tork_ff=0.0, havada=False):
        """Yön vektörleriyle tutum kontrolü: dik konumda Euler tekilliği yoktur. (yatış, yön) hatasını derece döndürür."""
        t, y = hedef * DERECE, self.bas_yon
        d = m.govdeye((math.cos(t) * math.cos(y), math.cos(t) * math.sin(y), -math.sin(t)))
        b = m.govdeye((-math.sin(y), math.cos(y), 0.0))
        hp = math.atan2(-d[2], d[0])
        hy = math.atan2(d[1], max(d[0], 0.2))
        hr = math.atan2(b[2], b[1])
        self.int_p = sinirla(self.int_p + hp * 0.5 * self.dt * yetki, -0.5, 0.5)
        e = (0.8 if havada else 0.4) * (sinirla(3.0 * hp, -1.6, 1.6) - m.jiro[1]) + self.int_p
        a = 0.30 * (sinirla(3.0 * hr, -2.0, 2.0) - m.jiro[0]) + tork_ff
        r = 0.30 * (sinirla(2.5 * hy, -1.2, 1.2) - m.jiro[2])
        self._kumanda(yetki * e, yetki * a, yetki * r, self.ayar['hava_yatis'] if havada else 0.6)
        return abs(hr) / DERECE, abs(hy) / DERECE

    def _derinlik(self, m, hedef, alt, ust):
        """Derinliği tutmak için istenen yunuslama (derece)."""
        hata = -hedef - m.z
        if abs(hata) < 0.8:
            self.int_z = sinirla(self.int_z + hata * 2.0 * self.dt, -12, 12)
        if self.hiz_z is None:
            self.hiz_z = 0.0
        elif self.dt > 0:
            self.hiz_z += min(1.0, self.dt / 0.25) * ((m.z - self.z_once) / self.dt - self.hiz_z)
        if self.dt > 0:
            self.z_once = m.z
        return sinirla(10 * hata - 14 * self.hiz_z + self.int_z, alt, ust)

    def _ruzgara_don(self, m):
        """Çıkış rüzgâra karşı olsun diye yüzerken yavaşça döner. True: yön çıkışa uygun."""
        if not self.ayar['ruzgara_don']:
            return True
        if self.tip == SUDAN_KALK:  # henüz uçmadı: rüzgârı pilot söyler
            if self.ruzgar_yonu == 0:
                return True
            karsi = self.ruzgar_yonu * DERECE
        else:
            if m.ruzgar is None or m.ruzgar[1] < 1.5:
                return True
            karsi = m.ruzgar[0]
        uygun = abs(aci_sar(karsi - m.yon)) < 60 * DERECE
        if abs(aci_sar(self.bas_yon - m.yon)) <= 25 * DERECE:  # araç hedefe yetişsin
            adim = 12 * DERECE * self.dt
            self.bas_yon = aci_sar(self.bas_yon + sinirla(aci_sar(karsi - self.bas_yon), -adim, adim))
        return uygun

    # --- evreler. s: evrede geçen süre
    def _dusus(self, m, s):
        self.k.kanat = 1.0
        dal = 2.0 if self.tip == DAL_VE_BITIR else self.hedef_z
        if m.z > 0.35 and self.islak_t is None:
            # Burun uçuş yoluna baksın: girişte 4-8 derece hücum tepe yükü iki katına çıkarır. +5: burnun gecikmesi
            yol = math.atan2(-m.tirmanma, max(m.yer_hizi, 0.1)) / DERECE + 5
            self._tutum(m, -sinirla(yol, 5, self.ayar['dalis_aci']), 0.9)
            if s > 15:
                self._gec('YUZER', 'UYARI suya ulasilamadi', m)
            return
        if self.islak_t is None:
            self.islak_t, self.int_p = m.t, 0.0
            self.olay('suya giris')
        w = m.t - self.islak_t
        yetki = self.ayar['giris_yetki']
        self.k.su_motoru = 1.0 if w > 0.2 else 0.0  # hızı koru: kuyruk ancak akışla tutar
        self._tutum(m, -5 if m.z > -dal + 1 else 10, yetki if w < 0.3 else sinirla((w - 0.3) / 0.3, yetki, 1))
        if w > 1.0:
            if self.tip == DAL_VE_BITIR:
                self._gec('YUZER', 'gorev sonu: yuzeye cik', m)
            else:
                self._gec('YUZ', f'yuzme, hedef {dal:.1f} m', m)

    def _yuz(self, m, s):
        self.k.kanat = 1.0
        self.k.su_motoru = 1.0 if m.z < -self.hedef_z - 0.7 else self.ayar['yuzme_gaz']
        uygun = self._ruzgara_don(m)
        self._tutum(m, self._derinlik(m, self.hedef_z, -15, 20), 1)
        if s > self.yuzme_suresi and (uygun or s > self.yuzme_suresi + 30):
            self._gec('BATIR', 'cikis kosusu', m)

    def _batir(self, m, s):
        derin = self.ayar['kosu_derinligi']
        self.k.kanat, self.k.su_motoru = 1.0, 1.0
        if s < 2 and abs(m.yunuslama) < 60:
            self.bas_yon = m.yon
        uygun = s < 2 or self._ruzgara_don(m)
        yatis, yon = self._tutum(m, self._derinlik(m, derin + 0.3, -16, 15), sinirla(s / 0.8, 0, 1))
        if m.z < -derin and m.yunuslama > -4 and yatis < 15 and yon < 30 and (uygun or s > 40):
            self.ciktim, self.z_tepe = False, m.z
            self._gec('CIKIS', 'tirman', m)
        elif s > 50:
            self._gec('YUZER', 'UYARI batamadi, yuzuyor', m)

    def _cikis(self, m, s):
        hava = m.z + BURUN * math.sin(m.yunuslama * DERECE) > 0.12
        self.k.hava_motoru, self.k.su_motoru = float(hava), float(m.z < 0.9)
        self.k.kanat = 0.0 if m.z > self.ayar['acma_irtifa'] else 1.0  # kanat yalnız su üstüne çıkınca açılır
        if hava and not self.ciktim:
            self.ciktim, self.int_p = True, 0.0  # su altında biriken burun-yukarı integrali havada takla attırır
        self._tutum(m, self.ayar['hava_aci'] if m.z > 0.4 else self.ayar['cikis_aci'], 1, 0.45 * hava, m.z > 0.7)
        self.z_tepe = max(self.z_tepe, m.z)
        if self.z_tepe > 0.3 and m.z < 0:  # çıkıp geri düştü: kanat yüzeyde yarı açık kalmasın, kapat ve baştan dal
            self.k.kanat = 1.0
            self._gec('BATIR', 'UYARI suya dustu, tekrar', m)
        elif m.z > self.ayar['devir_irtifa']:
            self._gec('DEVRIL', 'sudan cikti, hizlaniyor', m)
        elif s > 20:  # dipten (12 m) yüzeye varmak tek başına 12 s sürer
            self.deneme += 1
            if self.deneme >= self.ayar['deneme']:
                self._gec('YUZER', 'UYARI cikis basarisiz, yuzuyor', m)
            else:
                self._gec('BATIR', 'UYARI cikis tekrar deneniyor', m)

    def _devril(self, m, s):
        yatis = self._hizlan(m)
        esik = self.irtifa if self.tip == SUDAN_KALK else 8
        if m.hava_hizi > 15 and 0 < m.yunuslama < 35 and yatis < 30 and m.z > esik:
            self._bitir(True, f'ucusta, {m.hava_hizi:.0f} m/s {m.z:.0f} m', m)
        elif m.z < 0.2:
            self._gec('BATIR', 'UYARI suya dustu, tekrar', m)
        elif s > 25:
            self._bitir(True, 'UYARI hizlanma suresi doldu', m)

    def _hizlan(self, m):
        """Dikey tırmanıştan kanat üstünde uçuşa. Burun hedefi hıza bağlı: hızdan önce kaldırmak kanadı perdövitese sokar."""
        self.k.kanat, v = 0.0, m.hava_hizi
        self.k.hava_motoru = 0.7 if v > 16 else 1.0  # hız gelince pervane torkunu azalt
        if abs(m.yunuslama) < 65:
            self.bas_yon = m.yon
        hedef = 13 if v > 15 else min(self.ayar['hava_aci'], sinirla(62 - 3.8 * v, 8, 60))
        return self._tutum(m, hedef, 1, 0.55 * sinirla(1 - v / 15, 0, 1), v < 13)[0]

    def _yuzer(self, m, s):
        """Kanat katlı yüzeye çık, orada bir kez aç ve kal."""
        if self.yuzey_t is None:
            # Son 1,5 metrede yavaş ve yatık: tam gazla gelen araç sudan fırlar, yan rüzgâr onu devirir
            yakin = m.z > -1.5
            self.k.kanat, self.k.su_motoru = 1.0, 0.6 if yakin else 1.0
            self._ruzgara_don(m)
            self._tutum(m, 12 if yakin else 25, 1)
            if m.z > -0.25 or s > 35:
                self.yuzey_t = m.t
            return
        # Önce yavaşla: yüzerken (2,8 m/s) açılan kanadı su yakalar, araç takla atar ve 45 g görür
        w = m.t - self.yuzey_t - YAVASLA
        self.k.kanat = float(w < 0)
        if w < 1.5:  # katlıyken burun ağırdır: kanat açılana dek burnu yukarıda tut
            self.k.su_motoru = 0.3 if w >= 0 else 0.0
            self._tutum(m, 12, 1)
        if w > 7:
            self._bitir(self.tip == DAL_VE_BITIR, 'yuzeyde', m)

    def _tut(self, m, s):
        """Geçiş bitti; ArduPlane devralana dek havada düz tırmanış, suda motorsuz bekleme."""
        if m.z > 1.0:
            self._hizlan(m)
        else:
            self.k.kanat = 0.0

    def _bekle(self, m, s):
        pass
