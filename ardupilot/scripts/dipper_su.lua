--[[
Dipper su geçiş betiği (ArduPlane 4.7 AP_Scripting).

AUTO görevindeki NAV_SCRIPT_TIME (42702) maddesiyle çağrılır:
  param1 = 1  sudan kalkış         param3 = bırakılacak irtifa (m)
  param1 = 2  dal, yüz, çık        param3 = derinlik (m), param4 = yüzme süresi (s)
  param1 = 3  dal ve yüzeye çıkıp yüz (görev sonu)

Kanallar (ardupilot/dipper.param ile aynı):
  1 kanatçık  2 sol kuyruk  3 hava motoru  4 sağ kuyruk  5 dümen  6 kanat katlama  7 su motoru
Madde dışında yalnız 6 ve 7'ye dokunur: kanat açık, su motoru kapalı.
]]

local CMD = { KALKIS = 1, DALIS = 2, BITIR = 3 }
local CH = { AIL = 0, SOL = 1, GAZ = 2, SAG = 3, DUM = 4, KATLA = 5, SU = 6 }
local BILGI, UYARI = 6, 4
local DT = 10 -- ms

local TABLO, ONEK = 71, "DIP_"
assert(param:add_table(TABLO, ONEK, 12), "DIP_ parametre tablosu eklenemedi")
local function yeni_param(i, ad, v)
  assert(param:add_param(TABLO, i, ad, v), "parametre eklenemedi: " .. ad)
  local p = Parameter()
  assert(p:init(ONEK .. ad), "parametre bulunamadı: " .. ad)
  return p
end
local P_CIKIS = yeni_param(1, "CIKIS_ACI", 75) -- derece, sudan çıkış yunuslaması
local P_DALIS = yeni_param(2, "DALIS_ACI", 55) -- derece, havadan dalış yunuslaması (burun aşağı)
local P_YUZGAZ = yeni_param(3, "YUZME_GAZ", 0.65) -- 0..1, su altı seyir gazı
local P_HIZLAN = yeni_param(4, "KOSU_M", 3.0) -- m, çıkıştan önce inilecek derinlik
local P_GPS = yeni_param(5, "GPS_KES", 0) -- 1: SITL'de su altında GPS kesilir (gerçekçi)
local P_CEKIS = yeni_param(7, "CEKIS_KAT", 0.0) -- burun kaldırırken katlama oranı (0 açık, 1 katlı)
local P_DEVIR = yeni_param(8, "DEVIR_M", 1.5) -- m, dikeyden yatmaya başlanan irtifa
local P_ACMA = yeni_param(9, "ACMA_M", -0.4) -- m, çıkışta kanat açmanın başladığı yükseklik
local P_YUZKAT = yeni_param(10, "YUZME_KAT", 0.2) -- su altı seyirde katlama oranı (trim için kısmen açık)
local P_HAVACI = yeni_param(11, "HAVA_ACI", 65) -- derece, su üstüne çıkar çıkmaz hedef yunuslama
local P_DENEME = yeni_param(6, "DENEME", 2) -- çıkış en çok kaç kez denensin

local d2r = math.pi / 180
local function sinirla(v, a, b) return math.max(a, math.min(b, v)) end
local function simdi() return millis():tofloat() * 0.001 end

local is = nil -- çalışan madde: {id, cmd, a1, a2}
local faz, faz_t, bas_yon = nil, 0, 0
local int_p, int_z = 0, 0
local deneme = 0
local ciktim = false -- burun bu çıkışta sudan çıktı mı
local hiz_z, z_once = nil, 0 -- basınçtan süzülmüş düşey hız (su altında GPS'e güvenilmez)
local islak_t = nil
local sim_gps = Parameter()
local sim_gps_var = sim_gps:init("SIM_GPS1_ENABLE")

local function pwm(ch, v) SRV_Channels:set_output_pwm_chan_timeout(ch, math.floor(v + 0.5), 60) end
local function kumanda(e, a, r, kuyruk_yatis)
  -- e: + burun yukarı, a: + sağa yatış, r: + burun sağa
  pwm(CH.AIL, 1500 + 500 * sinirla(a, -1, 1))
  local y = kuyruk_yatis or 0.6
  a = sinirla(a, -y, y) -- iki kuyruk hem yunuslama hem yatış verir: yatışa öncelik
  e = sinirla(e, -1 + math.abs(a), 1 - math.abs(a))
  pwm(CH.SOL, 1500 + 500 * sinirla(-e + a, -1, 1))
  pwm(CH.SAG, 1500 + 500 * sinirla(-e - a, -1, 1))
  pwm(CH.DUM, 1500 + 500 * sinirla(r, -1, 1))
end
local function motorlar(hava, su)
  pwm(CH.GAZ, 1000 + 1000 * sinirla(hava, 0, 1))
  pwm(CH.SU, 1000 + 1000 * sinirla(su, 0, 1))
end
local function kanat(kat) pwm(CH.KATLA, 1000 + 1000 * kat) end

local function irtifa() return baro:get_altitude() end -- su altında basınç sensörünün yerini tutar

local function yunuslama()
  local x = Vector3f()
  x:x(1)
  return math.asin(sinirla(-ahrs:body_to_earth(x):z(), -1, 1)) / d2r
end

-- Yön kosinüsleriyle tutum kontrolü: dik konumda Euler tekilliği yoktur.
-- havada = true: pervane akımındaki kuyruk için kazançlar; yatışa az, yunuslamaya çok yetki.
local function tutum(hedef_yunus, yetki, tork_ff, havada)
  local t, y = hedef_yunus * d2r, bas_yon
  local xd, yd = Vector3f(), Vector3f()
  xd:x(math.cos(t) * math.cos(y)) xd:y(math.cos(t) * math.sin(y)) xd:z(-math.sin(t))
  yd:x(-math.sin(y)) yd:y(math.cos(y)) -- hedef yönün sağı; yunuslama hatasından bağımsız
  local d, b = ahrs:earth_to_body(xd), ahrs:earth_to_body(yd)
  local hp = math.atan(-d:z(), d:x())
  local hy = math.atan(d:y(), math.max(d:x(), 0.2))
  local hr = math.atan(b:z(), b:y())
  local g = ahrs:get_gyro()
  int_p = sinirla(int_p + hp * 0.5 * DT * 0.001 * yetki, -0.5, 0.5)
  local e = (havada and 0.8 or 0.4) * (sinirla(3.0 * hp, -1.6, 1.6) - g:y()) + int_p
  local a = 0.30 * (sinirla(3.0 * hr, -2.0, 2.0) - g:x()) + (tork_ff or 0)
  local r = 0.30 * (sinirla(2.5 * hy, -1.2, 1.2) - g:z())
  kumanda(yetki * e, yetki * a, yetki * r, havada and 0.35 or 0.6)
  return math.abs(hr) / d2r, math.abs(hy) / d2r
end

local function gec(yeni, mesaj)
  faz, faz_t = yeni, simdi()
  int_z = 0
  gcs:send_text(BILGI, "DIP: " .. mesaj)
end

local function gps(acik)
  if sim_gps_var and P_GPS:get() > 0.5 then sim_gps:set(acik and 1 or 0) end
end

local function basla(id, cmd, a1, a2)
  is = { id = id, cmd = cmd, a1 = a1 or 0, a2 = a2 or 0 }
  bas_yon = ahrs:get_yaw_rad()
  int_p, deneme, islak_t = 0, 0, nil
  if cmd == CMD.KALKIS then gec("BATIR", "sudan kalkis: once dal")
  elseif cmd == CMD.DALIS or cmd == CMD.BITIR then gec("DUSUS", "dalis: kanat katla, motor dur")
  else
    gcs:send_text(UYARI, "DIP: bilinmeyen komut " .. tostring(cmd))
    vehicle:nav_script_time_done(id)
    is = nil
  end
end

local function bitir(mesaj)
  gps(true)
  gcs:send_text(BILGI, "DIP: " .. mesaj)
  vehicle:nav_script_time_done(is.id)
  is, faz = nil, nil
end

local adim = {}

-- Havadan ballistik dalış. Suya girince kuyruk 0,4 s nötr: 16 m/s'de suda yetki ~50 kat artar.
function adim.DUSUS(z, s)
  -- Tam katlıyken kaldırma merkezi ağırlık merkezinin 18 cm gerisindedir: burun aşağı kalır.
  -- Çarpma geçince kanadı trim konumuna aç.
  kanat(islak_t and simdi() - islak_t > 0.3 and P_YUZKAT:get() or 1)
  local dal = is.cmd == CMD.BITIR and 2.0 or is.a1
  if z > 0.35 and not islak_t then
    motorlar(0, 0)
    tutum(-P_DALIS:get(), 0.9)
    if s > 15 then gec("YUZER", "UYARI suya ulasilamadi") end
    return
  end
  if not islak_t then
    islak_t = simdi()
    int_p = 0
    gps(false)
    gcs:send_text(BILGI, "DIP: suya giris")
  end
  local w = simdi() - islak_t
  motorlar(0, w > 0.2 and P_YUZGAZ:get() or 0)
  tutum(z > -dal and -25 or 0, sinirla((w - 0.4) / 0.8, 0, 1))
  if w > 1.3 then
    if is.cmd == CMD.BITIR then gec("YUZER", "gorev sonu: yuzeye cik")
    else hiz_z, z_once = nil, z gec("YUZ", string.format("yuzme, hedef %.1f m", dal)) end
  end
end

function adim.YUZ(z, s)
  kanat(P_YUZKAT:get())
  motorlar(0, P_YUZGAZ:get())
  local hata = -is.a1 - z
  if math.abs(hata) < 0.8 then int_z = sinirla(int_z + hata * 2.0 * DT * 0.001, -12, 12) end
  hiz_z = hiz_z and hiz_z + 0.04 * ((z - z_once) / (DT * 0.001) - hiz_z) or 0
  z_once = z
  tutum(sinirla(16 * hata - 14 * hiz_z + int_z, -30, 30), 1)
  if s > is.a2 then gec("BATIR", "cikis kosusu") end
end

-- Çıkış için yeterli koşu mesafesi: hedef derinliğe in.
function adim.BATIR(z, s)
  local derin = P_HIZLAN:get()
  kanat(z < -derin - 1 and P_CEKIS:get() or 1) -- fazla indiyse burnu kaldırabilmek için aç
  motorlar(0, 1)
  if s < 2 and math.abs(yunuslama()) < 60 then bas_yon = ahrs:get_yaw_rad() end -- eldeki yön yeterli
  -- Hedef derinliğin altında düzleş: yeniden denemede önce yön ve yatış toplanır
  local yatis, yon = tutum(z > -derin and -35 or sinirla(-8 * (derin + 0.5 + z), 0, 20), sinirla(s / 0.8, 0, 1))
  if z < -derin and yatis < 15 and yon < 20 then
    gec("CIKIS", "tirman, burun " .. math.floor(P_CIKIS:get()))
    ciktim = false
  elseif s > 25 then gec("YUZER", "UYARI batamadi, yuzuyor") end
end

function adim.CIKIS(z, s)
  local yun = yunuslama()
  local burun = z + 0.513 * math.sin(yun * d2r)
  local hava = burun > 0.12 and 1 or 0
  motorlar(hava, z < 0.9 and 1 or 0)
  -- Tam katlı kanadın basınç merkezi çok geridedir ve burnu bastırır. Burnu kaldırırken
  -- kısmen aç, dikleşince sürüklemeyi azaltmak için katla, su üstüne çıkınca tam aç.
  kanat(z > P_ACMA:get() and 0 or (yun < 60 and P_CEKIS:get() or 1))
  if hava == 1 and not ciktim then
    ciktim = true
    int_p = 0 -- su altında biriken burun-yukarı integrali havada takla attırır
  end
  -- Pervane tepki torku gövdeyi sola yatırır; ileri besleme
  tutum(z > 0.4 and P_HAVACI:get() or P_CIKIS:get(), 1, hava * 0.3, z > 0.7)
  if z > 0.3 then gps(true) end
  if z > P_DEVIR:get() then
    gec("DEVRIL", "sudan cikti, hizlaniyor")
    return
  end
  if s > 12 then
    deneme = deneme + 1
    if deneme >= P_DENEME:get() then gec("YUZER", "UYARI cikis basarisiz, yuzuyor")
    else gec("BATIR", "UYARI cikis tekrar deneniyor") end
  end
end

-- Dikey tırmanıştan kanat üstünde uçuşa geçiş
function adim.DEVRIL(z, s)
  kanat(0)
  local hiz = ahrs:airspeed_EAS() or 0
  -- Hız gelince gazı kıs: pervane torku azalır, yatış toplanır
  motorlar(hiz > 16 and 0.7 or 1, 0)
  -- Yön artık önemsiz: eldeki yönü koru ki yatış hatası doğru hesaplansın
  if math.abs(yunuslama()) < 65 then bas_yon = ahrs:get_yaw_rad() end
  -- Burun hedefi hıza bağlı. Hızdan önce burnu yüksek tutmak kanadı perdövitese sokar (hücum > 12)
  -- ve kanatçıklar pervane torkunu yenemez.
  local hedef = math.min(P_HAVACI:get(), sinirla(62 - 3.8 * hiz, 8, 60))
  if hiz > 15 then hedef = 13 end -- hız tamam, tırman
  local yatis = tutum(hedef, 1, 0.3 * sinirla(1 - hiz / 15, 0, 1), hiz < 9)
  local yun = yunuslama()
  -- ArduPlane'e ancak düzgün bir uçuş durumunda bırak
  if hiz > 15 and yun > 0 and yun < 35 and yatis < 30 and z > (is.cmd == CMD.KALKIS and is.a1 or 8) then
    bitir(string.format("ucusta, %.0f m/s %.0f m", hiz, z))
  elseif z < 0.2 then gec("BATIR", "UYARI suya dustu, tekrar")
  elseif s > 25 then bitir("UYARI hizlanma suresi doldu") end
end

function adim.YUZER(z, s)
  kanat(s > 2 and 0 or 1)
  motorlar(0, 0)
  kumanda(0, 0, 0)
  if s > 8 then
    gps(true)
    if is.cmd == CMD.BITIR then arming:disarm() end
    bitir("yuzeyde")
  end
end

local function guncelle()
  local id, cmd, a1, a2 = vehicle:nav_script_time()
  if id and arming:is_armed() then
    if not is or is.id ~= id then basla(id, cmd, a1, a2) end
    if is then
      adim[faz](irtifa(), simdi() - faz_t)
      -- AUTO, maddeyi canlı saymak için bu çağrıyı bekler. Çıkışları yukarıda biz yazıyoruz.
      vehicle:set_target_throttle_rate_rpy(0, 0, 0, 0)
    end
  else
    if is then
      gps(true)
      gcs:send_text(UYARI, "DIP: madde kesildi")
      is, faz = nil, nil
    end
    kanat(0)
    pwm(CH.SU, 1000)
  end
end

local function korumali()
  local ok, err = pcall(guncelle)
  if not ok then
    gcs:send_text(3, "DIP HATA: " .. tostring(err))
    return korumali, 1000
  end
  return korumali, DT
end

gcs:send_text(BILGI, "DIP: su gecis betigi hazir")
return korumali()
