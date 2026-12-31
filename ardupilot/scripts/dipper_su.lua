--[[
Dipper su geçiş betiği (ArduPlane 4.7 AP_Scripting).

AUTO görevindeki NAV_SCRIPT_TIME (42702) maddesiyle çağrılır:
  param1 = 1  sudan kalkış         param3 = bırakılacak irtifa (m), param4 = rüzgârın geldiği yön (derece, 0 = bilinmiyor)
  param1 = 2  dal, yüz, çık        param3 = derinlik (m), param4 = yüzme süresi (s)
  param1 = 3  dal ve yüzeye çıkıp yüz (görev sonu)

Kanallar (ardupilot/dipper.param ile aynı):
  1 kanatçık  2 sol kuyruk  3 hava motoru  4 sağ kuyruk  5 dümen  6 kanat katlama  7 su motoru
Madde dışında yalnız 6 ve 7'ye dokunur: kanat açık, su motoru kapalı.

ROS 2 ile çalışırken kontrol dipper_ros/gecis_kontrol node'undadır. Node servo komutlarını RC kanal 9-15'e, her mesajda
değişen bir sayacı kanal 16'ya yazar; bu betik onları servolara geçirir. Sayaç durursa araç yedek kontrolle yüzeye çıkar.
]]

local CMD = { KALKIS = 1, DALIS = 2, BITIR = 3 }
local CH = { AIL = 0, SOL = 1, GAZ = 2, SAG = 3, DUM = 4, KATLA = 5, SU = 6 }
local BILGI, UYARI = 6, 4
local DT = 10 -- ms
local YAVASLA = 1.2 -- s, yüzeyde kanat açılmadan önce motorsuz yavaşlama

local TABLO, ONEK = 71, "DIP_"
assert(param:add_table(TABLO, ONEK, 12), "DIP_ parametre tablosu eklenemedi")
local function yeni_param(i, ad, v)
  assert(param:add_param(TABLO, i, ad, v), "parametre eklenemedi: " .. ad)
  local p = Parameter()
  assert(p:init(ONEK .. ad), "parametre bulunamadı: " .. ad)
  return p
end
local P_CIKIS = yeni_param(1, "CIKIS_ACI", 75) -- derece, sudan çıkış yunuslaması
local P_DALIS = yeni_param(2, "DALIS_ACI", 45) -- derece, havadan dalışta en çok burun aşağı; hedef uçuş yolunun açısıdır
local P_YUZGAZ = yeni_param(3, "YUZME_GAZ", 0.9) -- 0..1, su altı seyir gazı; kanat katlıyken 1,5 m/s altında burun düşer
local P_HIZLAN = yeni_param(4, "KOSU_M", 5.5) -- m, çıkıştan önce inilecek derinlik (katlı kanatla burnu 45 dereceye kaldırmak ~3 m ister)
local P_GPS = yeni_param(5, "GPS_KES", 0) -- 1: SITL'de su altında GPS kesilir (gerçekçi)
local P_DEVIR = yeni_param(8, "DEVIR_M", 1.5) -- m, dikeyden yatmaya başlanan irtifa
local P_ACMA = yeni_param(9, "ACMA_M", -0.2) -- m, çıkışta kanat açmanın başladığı ağırlık merkezi yüksekliği (gövdenin önü dışarıda)
local P_HAVACI = yeni_param(11, "HAVA_ACI", 65) -- derece, su üstüne çıkar çıkmaz hedef yunuslama
local P_GIRIS = yeni_param(7, "GIRIS_YET", 0.15) -- 0..1, suya giriş anındaki kuyruk yetkisi
local P_RUZGAR = yeni_param(10, "RUZGAR_DON", 1) -- 1: su altında rüzgâra dön ki çıkış rüzgâra karşı olsun
local P_YATIS = yeni_param(12, "HAVA_YATIS", 0.7) -- 0..1, çıkışta kuyruğun yatışa ayırabileceği pay (pervane torkuna karşı)
local P_DENEME = yeni_param(6, "DENEME", 2) -- çıkış en çok kaç kez denensin

local d2r = math.pi / 180
local function sinirla(v, a, b) return math.max(a, math.min(b, v)) end
local function simdi() return millis():tofloat() * 0.001 end

local is = nil -- çalışan madde: {id, cmd, a1, a2}
local faz, faz_t, bas_yon = nil, 0, 0
local int_p, int_z = 0, 0
local deneme = 0
local yuzey_t = nil -- YUZER: yüzeye varılan an
local z_tepe = 0 -- bu çıkışta varılan en yüksek nokta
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
-- havada = true: pervane akımındaki kuyruk için kazançlar. Düşük hızda pervane torkunu kanatçık değil bu kuyruk yener.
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
  kumanda(yetki * e, yetki * a, yetki * r, havada and P_YATIS:get() or 0.6)
  return math.abs(hr) / d2r, math.abs(hy) / d2r
end

-- Basınçtan derinlik tutma: istenen yunuslama. Katlı kanatla burun yavaş döndüğü için sınırlar dardır.
local function derinlik(z, hedef, alt, ust)
  local hata = -hedef - z
  if math.abs(hata) < 0.8 then int_z = sinirla(int_z + hata * 2.0 * DT * 0.001, -12, 12) end
  hiz_z = hiz_z and hiz_z + 0.04 * ((z - z_once) / (DT * 0.001) - hiz_z) or 0
  z_once = z
  return sinirla(10 * hata - 14 * hiz_z + int_z, alt, ust)
end

-- Arkadan 5 m/s rüzgârla çıkan aracın hava hızı yetmez, geri düşer. Yüzerken yavaşça rüzgâra dön.
local function aci_sar(a) return math.atan(math.sin(a), math.cos(a)) end
-- true: çıkışa uygun yönde (rüzgâra 60 dereceden yakın, ya da rüzgâr önemsiz)
local function ruzgara_don()
  if P_RUZGAR:get() < 0.5 then return true end
  local karsi
  if is.cmd == CMD.KALKIS then -- henüz uçmadı: rüzgârı pilot söyler
    if is.a2 == 0 then return true end
    karsi = is.a2 * d2r
  else
    local w = ahrs:wind_estimate()
    if not w or math.sqrt(w:x() ^ 2 + w:y() ^ 2) < 1.5 then return true end
    karsi = math.atan(-w:y(), -w:x())
  end
  local uygun = math.abs(aci_sar(karsi - ahrs:get_yaw_rad())) < 60 * d2r
  if math.abs(aci_sar(bas_yon - ahrs:get_yaw_rad())) > 25 * d2r then return uygun end -- araç hedefe yetişsin
  local adim_ = 12 * d2r * DT * 0.001
  bas_yon = aci_sar(bas_yon + sinirla(aci_sar(karsi - bas_yon), -adim_, adim_))
  return uygun
end

local function gec(yeni, mesaj)
  faz, faz_t = yeni, simdi()
  int_z, yuzey_t, hiz_z = 0, nil, nil
  gcs:send_text(mesaj:find("^UYARI") and UYARI or BILGI, "DIP: " .. mesaj)
end

local yedek = false -- ROS 2 koptu, betik aracı kurtarıyor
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
  if yedek then
    if irtifa() > 1 then vehicle:set_mode(12) end -- LOITER: havada bekle
    is, faz, yedek = nil, nil, false
    return
  end
  vehicle:nav_script_time_done(is.id)
  is, faz = nil, nil
end

local adim = {}

-- Havadan balistik dalış. Suya girişte hız 0,3 s içinde 17'den 3 m/s'ye düşer. O anda kuyruk çok güçlüdür:
-- küçük (GIRIS_YET) ve sönümlü bir kumanda, sonradan 5 m derinlik isteyecek toparlanmayı orada yapar.
function adim.DUSUS(z, s)
  kanat(1)
  local dal = is.cmd == CMD.BITIR and 2.0 or is.a1
  if z > 0.35 and not islak_t then
    motorlar(0, 0)
    -- Burun uçuş yoluna baksın: girişte 4-8 derece hücum tepe yükü iki katına çıkarır
    local v = ahrs:get_velocity_NED()
    local yol = v and math.atan(v:z(), math.sqrt(v:x() ^ 2 + v:y() ^ 2)) / d2r + 5 or 30 -- +5: burnun gecikmesi
    tutum(-sinirla(yol, 5, P_DALIS:get()), 0.9)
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
  motorlar(0, w > 0.2 and 1 or 0) -- hızı koru: kuyruk ancak akışla tutar
  tutum(z > -dal + 1 and -5 or 10, w < 0.3 and P_GIRIS:get() or sinirla((w - 0.3) / 0.3, P_GIRIS:get(), 1))
  if w > 1.0 then
    if is.cmd == CMD.BITIR then gec("YUZER", "gorev sonu: yuzeye cik")
    else gec("YUZ", string.format("yuzme, hedef %.1f m", dal)) end
  end
end

function adim.YUZ(z, s)
  kanat(1)
  motorlar(0, z < -is.a1 - 0.7 and 1 or P_YUZGAZ:get())
  local uygun = ruzgara_don()
  tutum(derinlik(z, is.a1, -15, 20), 1)
  if s > is.a2 and (uygun or s > is.a2 + 30) then gec("BATIR", "cikis kosusu") end
end

-- Çıkış için yeterli koşu mesafesi: hedef derinliğe in.
function adim.BATIR(z, s)
  local derin = P_HIZLAN:get()
  kanat(1)
  motorlar(0, 1)
  if s < 2 and math.abs(yunuslama()) < 60 then bas_yon = ahrs:get_yaw_rad() end -- eldeki yön yeterli
  local uygun = s < 2 or ruzgara_don()
  -- Katlı kanatla burun yavaş kalkar: dik dalan araç dibe vurur. Sığ açıyla in, düzleş, sonra tırman.
  local yatis, yon = tutum(derinlik(z, derin + 0.3, -16, 15), sinirla(s / 0.8, 0, 1))
  if z < -derin and yunuslama() > -4 and yatis < 15 and yon < 30 and (uygun or s > 40) then
    gec("CIKIS", "tirman")
    ciktim, z_tepe = false, z
  elseif s > 50 then gec("YUZER", "UYARI batamadi, yuzuyor") end
end

function adim.CIKIS(z, s)
  local yun = yunuslama()
  local burun = z + 0.513 * math.sin(yun * d2r)
  local hava = burun > 0.12 and 1 or 0
  motorlar(hava, z < 0.9 and 1 or 0)
  kanat(z > P_ACMA:get() and 0 or 1) -- kanat yalnız su üstüne çıkınca açılır
  if hava == 1 and not ciktim then
    ciktim = true
    int_p = 0 -- su altında biriken burun-yukarı integrali havada takla attırır
  end
  -- Pervane tepki torku gövdeyi sola yatırır; ileri besleme
  tutum(z > 0.4 and P_HAVACI:get() or P_CIKIS:get(), 1, hava * 0.45, z > 0.7)
  if z > 0.3 then gps(true) end
  z_tepe = math.max(z_tepe, z)
  if z_tepe > 0.3 and z < 0 then -- çıkıp geri düştü: kanat yüzeyde yarı açık kalmasın, kapat ve baştan dal
    kanat(1)
    gec("BATIR", "UYARI suya dustu, tekrar")
    return
  end
  if z > P_DEVIR:get() then
    gec("DEVRIL", "sudan cikti, hizlaniyor")
    return
  end
  if s > 20 then -- dipten (12 m) yüzeye varmak tek başına 12 s sürer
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
  local yatis = tutum(hedef, 1, 0.55 * sinirla(1 - hiz / 15, 0, 1), hiz < 13)
  local yun = yunuslama()
  -- ArduPlane'e ancak düzgün bir uçuş durumunda bırak
  if hiz > 15 and yun > 0 and yun < 35 and yatis < 30 and z > (is.cmd == CMD.KALKIS and is.a1 or 8) then
    bitir(string.format("ucusta, %.0f m/s %.0f m", hiz, z))
  elseif z < 0.2 and yedek then gec("YUZER", "UYARI suya dustu, yuzeye cik")
  elseif z < 0.2 then gec("BATIR", "UYARI suya dustu, tekrar")
  elseif s > 25 then bitir("UYARI hizlanma suresi doldu") end
end

-- Kanat katlı yüzeye çık; orada bir kez aç: açık kanatla düz ve GNSS su üstünde yüzer.
function adim.YUZER(z, s)
  if not yuzey_t then
    kanat(1)
    -- Son 1,5 metrede yavaş ve yatık: tam gazla gelen araç sudan fırlar, yan rüzgâr onu devirir
    local yakin = z > -1.5
    motorlar(0, yakin and 0.6 or 1)
    ruzgara_don()
    tutum(yakin and 12 or 25, 1)
    if z > -0.25 or s > 35 then yuzey_t = s end
    return
  end
  -- Önce yavaşla: yüzerken (2,8 m/s) açılan kanadı su yakalar, araç takla atar ve 45 g görür
  local w = s - yuzey_t
  kanat(w < YAVASLA and 1 or 0)
  if w < YAVASLA + 1.5 then
    motorlar(0, w < YAVASLA and 0 or 0.3) -- katlıyken burun ağırdır: kanat açılana dek burnu yukarıda tut
    tutum(12, 1)
  else
    motorlar(0, 0)
    kumanda(0, 0, 0)
  end
  if w > 7 + YAVASLA then
    gps(true)
    if is.cmd == CMD.BITIR then arming:disarm() end
    bitir("yuzeyde")
  end
end

-- ROS 2 komut geçidi. "aktif": komutlar servolara yazıldı; "koptu": akış yarıda kesildi; nil: ROS komutu yok
local ROS_SAYAC, ROS_ILK, ROS_SURE = 16, 9, 0.3
local ros_son, ros_t, ros_acik, ros_gps, ros_yuzey_t = 0, 0, false, true, 0
local function ros_gecir()
  local sayac = rc:get_pwm(ROS_SAYAC) or 0
  if sayac < 1100 then -- hiç gelmedi ya da node temiz bıraktı
    ros_son, ros_acik = sayac, false
    return nil
  end
  if sayac ~= ros_son then
    ros_son, ros_t = sayac, simdi()
    ros_acik = true
  elseif not ros_acik then return nil
  elseif simdi() - ros_t > ROS_SURE then
    ros_acik = false
    return "koptu"
  end
  for i = 0, 6 do pwm(i, sinirla(rc:get_pwm(ROS_ILK + i) or 0, 1000, 2000)) end
  -- Su altında GPS olmaz: DIP_GPS_KES açıksa benzetimde de kes
  local z = irtifa()
  if z < -0.3 then ros_yuzey_t = simdi() end
  if ros_gps and z < -0.6 then ros_gps = false gps(false)
  elseif not ros_gps and (z > 0.3 or simdi() - ros_yuzey_t > 3) then ros_gps = true gps(true) end
  return "aktif"
end

local function yedege_gec()
  is, yedek = { id = -1, cmd = CMD.BITIR, a1 = 0, a2 = 0 }, true
  bas_yon = ahrs:get_yaw_rad()
  int_p, deneme, islak_t = 0, 0, nil
  ros_gps = true
  if irtifa() > 0.5 then gec("DEVRIL", "UYARI ROS 2 koptu, yedek kontrol: hizlan")
  else gec("YUZER", "UYARI ROS 2 koptu, yedek kontrol: yuzeye cik") end
end

local function guncelle()
  local ros = ros_gecir()
  if ros == "aktif" then
    is, faz, yedek = nil, nil, false
    return
  elseif ros == "koptu" and arming:is_armed() then yedege_gec() end
  if yedek then
    if arming:is_armed() then adim[faz](irtifa(), simdi() - faz_t)
    else is, faz, yedek = nil, nil, false end
    return
  end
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
