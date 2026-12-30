"""Otopilot mesajlarından aracın durumunu çıkaran saf mantık (ROS'suz sınanabilir)."""

# Lua betiğinin "DIP: ..." mesajı -> evre. İlk eşleşen kazanır.
EVRELER = (
    ('suya dustu', 'BATIR'), ('tekrar deneniyor', 'BATIR'), ('sudan kalkis', 'BATIR'), ('cikis kosusu', 'BATIR'),
    ('tirman', 'CIKIS'), ('sudan cikti', 'DEVRIL'), ('ucusta', 'UCUS'), ('hizlanma suresi', 'UCUS'),
    ('motor dur', 'DUSUS'), ('suya giris', 'DUSUS'), ('yuzme', 'YUZ'),
    ('cikis basarisiz', 'YUZER'), ('batamadi', 'YUZER'), ('gorev sonu', 'YUZER'), ('suya ulasilamadi', 'YUZER'),
    ('yuzeyde', 'BITTI'), ('madde kesildi', 'BEKLE'), ('betigi hazir', 'BEKLE'),
)


def evre_bul(metin):
    """STATUSTEXT metninden evre adı; betiğin mesajı değilse None."""
    if not metin.startswith('DIP: '):
        return None
    return next((ad for anahtar, ad in EVRELER if anahtar in metin), None)


def oran(pwm):
    """1000-2000 us darbeyi 0..1'e çevirir."""
    return min(1.0, max(0.0, (pwm - 1000) / 1000.0))


def su_altinda(derinlik, once, esik=0.3, histerezis=0.2):
    """Dalgada titremesin diye histerezisli: 0,3 m'de girer, 0,1 m'de çıkar."""
    return derinlik > (esik - histerezis if once else esik)
