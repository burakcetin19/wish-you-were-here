// Dipper hava-su aracı fizik çekirdeği. Gazebo'dan bağımsızdır; yalnız Eigen ister.
//
// Gövde ekseni FLU (X ileri, Y sol, Z yukarı), dünya ENU, su yüzeyi z=0.
// Her yüzey dilimi ve gövde dilimi kendi batıklık oranına göre hava veya su yoğunluğu görür;
// yüzeyi delip geçerken kuvvetler bu yüzden kademeli değişir.
#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace dipper {

using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;
using V6 = Eigen::Matrix<double, 6, 1>;
using M6 = Eigen::Matrix<double, 6, 6>;
using Quat = Eigen::Quaterniond;
constexpr double kG = 9.80665;
constexpr double kPi = M_PI;

inline M3 Skew(const V3 &v) {
  M3 m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}
inline double Clamp(double v, double a, double b) { return std::max(a, std::min(b, v)); }

struct MassProps { double m = 0; V3 c = V3::Zero(); M3 I = M3::Zero(); };

struct Strip {
  int grp;  // 0 sabit, 1 sağ kanat, 2 sol kanat
  V3 p, n, s;
  double chord, span, vol, a0, cm, clmax, ar;
  int ctrl;  // 0 yok, 1/2 sağ/sol kanatçık, 3/4 sağ/sol yatay kuyruk, 5 dümen
};
struct Seg { V3 p; double L, D, vol; };

struct Vehicle {
  V3 pivot;
  double sweepMax = 1.5;
  MassProps base, wing;  // wing: sağ kanat, menteşe miline göre
  std::vector<Strip> strips;
  std::vector<Seg> segs;
  std::map<std::string, double> k;

  double P(const std::string &n) const {
    auto it = k.find(n);
    if (it == k.end()) throw std::runtime_error("tuning.params içinde yok: " + n);
    return it->second;
  }

  static Vehicle Load(const std::string &dir) {
    Vehicle v;
    auto open = [&](const std::string &n) {
      std::ifstream f(dir + "/" + n);
      if (!f) throw std::runtime_error("açılamadı: " + dir + "/" + n);
      return f;
    };
    auto readMass = [](std::istream &s) {
      MassProps mp;
      double xx, yy, zz, xy, xz, yz;
      s >> mp.m >> mp.c.x() >> mp.c.y() >> mp.c.z() >> xx >> yy >> zz >> xy >> xz >> yz;
      mp.I << xx, xy, xz, xy, yy, yz, xz, yz, zz;
      return mp;
    };
    std::string line;
    auto f = open("vehicle.params");
    while (std::getline(f, line)) {
      line = line.substr(0, line.find('#'));
      std::istringstream s(line);
      std::string key;
      if (!(s >> key)) continue;
      if (key == "pivot") s >> v.pivot.x() >> v.pivot.y() >> v.pivot.z();
      else if (key == "sweep_max") s >> v.sweepMax;
      else if (key == "base") v.base = readMass(s);
      else if (key == "wing") v.wing = readMass(s);
      else if (key == "strip") {
        Strip e;
        s >> e.grp >> e.p.x() >> e.p.y() >> e.p.z() >> e.n.x() >> e.n.y() >> e.n.z() >> e.s.x() >>
            e.s.y() >> e.s.z() >> e.chord >> e.span >> e.vol >> e.a0 >> e.cm >> e.clmax >> e.ar >> e.ctrl;
        v.strips.push_back(e);
      } else if (key == "seg") {
        Seg e;
        s >> e.p.x() >> e.p.y() >> e.p.z() >> e.L >> e.D >> e.vol;
        v.segs.push_back(e);
      } else throw std::runtime_error("vehicle.params: bilinmeyen anahtar " + key);
      if (s.fail()) throw std::runtime_error("vehicle.params: bozuk satır: " + line);
    }
    auto g = open("tuning.params");
    while (std::getline(g, line)) {
      line = line.substr(0, line.find('#'));
      std::istringstream s(line);
      std::string key;
      double val;
      if (s >> key >> val) v.k[key] = val;
    }
    return v;
  }
};

// Otopilottan gelen, normalize komutlar.
struct Command {
  double ail = 0;      // +1: sağa yatış
  double stabR = 0;    // +1: firar kenarı aşağı (kuyrukta yukarı kuvvet, burun aşağı)
  double stabL = 0;
  double rud = 0;      // +1: burun sağa
  double air = 0;      // 0..1
  double water = 0;    // 0..1
  double sweep = 0;    // 0 açık .. 1 katlı
};

struct State {
  V3 pos = V3::Zero();   // dünya, gövde orijini
  Quat q = Quat::Identity();
  V3 v = V3::Zero();     // dünya ekseninde
  V3 w = V3::Zero();     // gövde ekseninde
};

struct Output {
  V3 force, torque;      // gövde orijinine, dünya ekseninde; yerçekimi HARİÇ
  V3 acc, alpha;         // beklenen ivme (dünya / gövde)
  V3 fluid;              // gövde ekseninde akışkan + itki + yüzdürme; ek kütle tepkisi hariç
  double submerged = 0;  // hacimce 0..1
  double airspeed = 0;   // gövde X boyunca, su dışında
  double thrustAir = 0, thrustWater = 0;
  double alphaDeg = 0;
  double slam = 0;       // N, suya giriş çarpma kuvveti
};

class Dynamics {
 public:
  explicit Dynamics(Vehicle veh) : v(std::move(veh)) { prevMa_.assign(v.strips.size() + v.segs.size() + 1, -1); }

  Vehicle v;
  double t = 0;
  // Eyleyici durumları (görselleştirme bunları okur)
  double sweep = 0, air = 0, water = 0, ail = 0, stabR = 0, stabL = 0, rud = 0;
  double noz = 0;  // su motoru yönü, kuyrukla aynı işaret: + itkiyi yukarı çevirir, burun iner

  double Surface(double x, double) const {
    const double a = v.k.count("wave_amp") ? v.k.at("wave_amp") : 0;
    if (a <= 0) return 0;
    const double kk = 2 * kPi / v.P("wave_len");
    return a * std::sin(kk * x - std::sqrt(kG * kk) * t);
  }

  // Kanat noktasını (menteşe ekseninde) gövde eksenine taşır. grp 1 sağ, 2 sol.
  M3 WingR(int grp) const {
    return Eigen::AngleAxisd(grp == 1 ? -sweep : sweep, V3::UnitZ()).toRotationMatrix();
  }
  V3 WingO(int grp) const { return V3(v.pivot.x(), grp == 1 ? -v.pivot.y() : v.pivot.y(), v.pivot.z()); }

  // Gövde orijinine göre bileşik kütle, ağırlık merkezi ve atalet
  MassProps Composite() const {
    MassProps c;
    auto add = [&](double m, const V3 &r, const M3 &I) {
      c.m += m;
      c.c += m * r;
      c.I += I + m * (r.squaredNorm() * M3::Identity() - r * r.transpose());
    };
    add(v.base.m, v.base.c, v.base.I);
    for (int g : {1, 2}) {
      M3 mir = M3::Identity();
      if (g == 2) mir(1, 1) = -1;
      const M3 R = WingR(g);
      add(v.wing.m, WingO(g) + R * (mir * v.wing.c), R * mir * v.wing.I * mir * R.transpose());
    }
    c.c /= c.m;
    return c;  // c.I orijine göre
  }

  void Actuate(const Command &c, double dt) {
    const double D = kPi / 180, r = v.P("servo_rate") * dt;
    auto slew = [](double &x, double tgt, double step) { x += Clamp(tgt - x, -step, step); };
    slew(ail, Clamp(c.ail, -1, 1) * v.P("ail_max_deg") * D, r);
    slew(stabR, Clamp(c.stabR, -1, 1) * v.P("stab_max_deg") * D, r);
    slew(stabL, Clamp(c.stabL, -1, 1) * v.P("stab_max_deg") * D, r);
    const double nm = v.k.count("nozzle_max_deg") ? v.k.at("nozzle_max_deg") : 0;  // 0: sabit nozul
    slew(noz, Clamp((c.stabR + c.stabL) / 2, -1, 1) * nm * D, r);
    slew(rud, Clamp(c.rud, -1, 1) * v.P("rud_max_deg") * D, r);
    slew(sweep, Clamp(c.sweep, 0, 1) * v.sweepMax, v.sweepMax / v.P("sweep_time") * dt);
    air += (Clamp(c.air, 0, 1) - air) * std::min(1.0, dt / v.P("air_tau"));
    water += (Clamp(c.water, 0, 1) - water) * std::min(1.0, dt / v.P("water_tau"));
  }

  Output Step(const State &s, const Command &cmd, double dt) {
    Actuate(cmd, dt);
    t += dt;
    Output o;
    const M3 R = s.q.toRotationMatrix(), Rt = R.transpose();
    const double rhoA = v.P("rho_air"), rhoW = v.P("rho_water");
    const V3 vb = Rt * s.v;
    const V3 windB = Rt * V3(v.P("wind_e"), v.P("wind_n"), 0);
    const V3 curB = Rt * V3(v.P("current_e"), v.P("current_n"), 0);
    const V3 up = Rt.col(2);  // dünya yukarısı, gövde ekseninde

    V3 F = V3::Zero(), T = V3::Zero();
    M6 Ma = M6::Zero(), MaBody = M6::Zero();
    double subVol = 0, totVol = 0;
    size_t idx = 0;
    auto apply = [&](const V3 &p, const V3 &f) { F += f; T += p.cross(f); };
    auto submersion = [&](const V3 &p, double h) {
      const V3 w = s.pos + R * p;
      return Clamp((Surface(w.x(), w.y()) - w.z()) / std::max(h, 0.02) + 0.5, 0, 1);
    };
    // d yönünde ma ek kütlesi olan nokta. Batarken artan ek kütle çarpma kuvveti doğurur.
    auto added = [&](const V3 &p, const V3 &d, double ma, const V3 &vrel, bool body) {
      V6 J;
      J.head<3>() = d;
      J.tail<3>() = p.cross(d);
      const M6 m = ma * J * J.transpose();
      Ma += m;
      if (body) MaBody += m;
      double &prev = prevMa_[idx];
      if (prev >= 0 && ma > prev && dt > 0) {
        // Adım başına momentum aktarımı parçanın kendi hızını tersine çeviremez
        const V3 f = -((ma - prev) / dt) * vrel.dot(d) * d;
        apply(p, f);
        o.slam += f.norm();
      }
      prev = ma;
    };

    // --- pervaneler
    const V3 pAir(0.513, 0, 0), dWat(std::cos(noz), 0, std::sin(noz));
    const V3 pWat = V3(-0.703, 0, 0) - 0.059 * dWat;  // mafsal ve pervane
    const double fAirWet = submersion(pAir, 0.05), fWatWet = submersion(pWat, 0.07);
    {
      const double vz = v.P("air_v_zero"), Va = (vb - windB).x();
      o.thrustAir = (1 - fAirWet) * std::max(0.0, v.P("air_thrust_max") * air * (air - std::max(Va, 0.0) / vz));
      apply(pAir, V3(o.thrustAir, 0, 0));
      T.x() -= v.P("air_torque_max") * air * air * (1 - fAirWet);
      const double vw = v.P("water_v_zero"), Vw = (vb - curB).dot(dWat);
      o.thrustWater = fWatWet * std::max(0.0, v.P("water_thrust_max") * water * (water - std::max(Vw, 0.0) / vw));
      apply(pWat, o.thrustWater * dWat);
      T += v.P("water_torque_max") * water * water * fWatWet * dWat;
    }
    // Pervane akımı: momentum teorisi
    const double Rp = v.P("air_prop_d") / 2, Ad = kPi * Rp * Rp;
    const double Va = std::max(0.0, (vb - windB).x());
    const double dV = std::sqrt(Va * Va + 2 * o.thrustAir / (rhoA * Ad)) - Va;

    // --- yüzey dilimleri
    double clSum = 0, clA = 0;
    const double cd0 = v.P("cd0_surf"), cfs = v.P("cf_span"), inceK = v.P("ince_kanat");
    struct Upstream { double m = 0, w = 0; } upW[3], upA[3];  // kanat başına, bir önceki dilimin bıraktığı akışkan
    for (const auto &e : v.strips) {
      V3 p = e.p, n = e.n, sp = e.s;
      if (e.grp) {
        const M3 W = WingR(e.grp);
        p = WingO(e.grp) + W * e.p;
        n = W * n;
        sp = W * sp;
      }
      const V3 c = n.cross(sp).dot(e.grp ? V3(WingR(e.grp).col(0)) : V3::UnitX()) > 0 ? V3(n.cross(sp)) : V3(sp.cross(n));
      const double h = std::abs(sp.dot(up)) * e.span + std::abs(c.dot(up)) * e.chord + 0.01;
      const double f = submersion(p, h), rho = f * rhoW + (1 - f) * rhoA;
      double defl = 0, da = 0;
      switch (e.ctrl) {
        case 1: defl = -ail; da = 0.45 * defl; break;
        case 2: defl = ail; da = 0.45 * defl; break;
        case 3: da = stabR; break;
        case 4: da = stabL; break;
        case 5: da = 0.55 * rud; break;
      }
      // Yüzeyi delen dilimin ıslak ve kuru kısmı ayrı hesaplanır: pervane akımı yalnız havadadır.
      auto fluid = [&](double w, double rhoF, V3 vr, bool isAir) {
        if (w <= 0) return;
        const double u = vr.dot(c), wn = vr.dot(n), us = vr.dot(sp);
        const double V2 = u * u + wn * wn, V = std::sqrt(V2);
        if (V > 1e-3) {
          double a = std::atan2(-wn, u);  // + hücum açısı: akım yüzeye -n tarafından gelir
          if (isAir && (e.ctrl == 3 || e.ctrl == 4)) a -= downwash_;
          const double ae = a - e.a0 + da;
          const double slope = 2 * kPi * 0.92 * e.ar / (e.ar + 2);
          const double aStall = e.clmax / slope;
          const double ex = std::exp(-Clamp((std::abs(ae) - aStall * 1.15) / 0.035, -40, 40));
          const double sig = 1 / (1 + ex);  // 0 bağlı, 1 kopmuş akım
          const double af = a + da;
          const double clL = Clamp(slope * ae, -1.3 * e.clmax, 1.3 * e.clmax);
          const double cl = (1 - sig) * clL + sig * 1.05 * std::sin(2 * af);
          const double cd = (1 - sig) * (cd0 + clL * clL / (kPi * 0.8 * e.ar)) + sig * (cd0 + 1.9 * std::pow(std::sin(af), 2));
          const double qS = 0.5 * rhoF * w * V2 * e.chord * e.span;
          const V3 dragDir = -(u * c + wn * n) / V;
          const V3 liftDir = (u * n - wn * c) / V;
          apply(p, qS * (cl * liftDir + cd * dragDir));
          if (e.cm != 0 && u > 0) T += (1 - sig) * e.cm * qS * e.chord * c.cross(n);
          if (e.grp && isAir) { clSum += w * cl * e.chord * e.span; clA += e.chord * e.span; }
        }
        apply(p, -0.5 * rhoF * w * cfs * 2 * e.chord * e.span * std::abs(us) * us * sp);
      };
      const V3 vp = vb + s.w.cross(p);
      V3 vAir = vp - windB;
      if (p.x() < 0.45 && std::hypot(p.y(), p.z()) < 0.85 * Rp) vAir.x() += 0.85 * dV;
      fluid(f, rhoW, vp - curB, false);
      fluid(1 - f, rhoA, vAir, true);
      apply(p, f * e.vol * rhoW * kG * up);
      subVol += f * e.vol;
      totVol += e.vol;
      const V3 mid = p - 0.25 * e.chord * c;  // ek kütle yarı kirişte etkir
      added(mid, n, rho * kPi / 4 * e.chord * e.chord * e.span, vb + s.w.cross(mid) - curB, false);

      // Katlı kanatta akım açıklık boyunca akar: her dilim, öndekinin harekete geçirdiği suyun içinden geçer.
      // Kuvvet = boyuna akan ek kütle momentumundaki artış (ince kanat teorisi). Ön kenarda taşıma, arkada
      // dönmeye karşı sönüm verir. Kiriş arkaya doğru daralırken iz momentumu taşır (Kutta): m azalmaz.
      if (e.grp) {
        const V3 out = e.grp == 1 ? V3(-sp) : sp;  // kökten uca
        const double hb = std::abs(c.dot(up)) * e.chord + 0.02;
        const double fIn = submersion(mid - 0.5 * e.span * out, hb), fOut = submersion(mid + 0.5 * e.span * out, hb);
        auto along = [&](Upstream &u, double rhoF, const V3 &vr, double wIn, double wOut) {
          const double m = std::max(u.m, rhoF * kPi / 4 * e.chord * e.chord), w = vr.dot(n);
          const double U = std::max(0.0, -vr.dot(out));
          apply(mid, -inceK * U * wIn * (m * w * wOut - u.m * u.w) * n);
          u = {m, w};
        };
        // Suya girerken dolan dilimin kuvveti yukarıdaki çarpma terimindedir; wOut onu iki kez saydırmaz.
        along(upW[e.grp], rhoW, vb + s.w.cross(mid) - curB, fIn, fOut);
        along(upA[e.grp], rhoA, vb + s.w.cross(mid) - windB, 1 - fIn, 1 - fOut);
      }
      ++idx;
    }
    downwash_ = clA > 0 ? 0.8 * 2 * (clSum / clA) / (kPi * 9.6) : 0;

    // --- gövde dilimleri
    double Ltot = 0;
    for (const auto &e : v.segs) Ltot += e.L * e.D;
    for (size_t i = 0; i < v.segs.size(); ++i) {
      const auto &e = v.segs[i];
      const double h = std::abs(up.x()) * e.L + std::sqrt(std::max(0.0, 1 - up.x() * up.x())) * e.D;
      const double f = submersion(e.p, h), rho = f * rhoW + (1 - f) * rhoA;
      const V3 vr = vb + s.w.cross(e.p) - (f * curB + (1 - f) * windB);
      const V3 vl(0, vr.y(), vr.z());
      apply(e.p, -0.5 * rho * v.P("cd_cross") * e.D * e.L * vl.norm() * vl);
      apply(e.p, V3(-0.5 * rho * v.P("cda_body") * (e.L * e.D / Ltot) * std::abs(vr.x()) * vr.x(), 0, 0));
      apply(e.p, f * e.vol * rhoW * kG * up);
      subVol += f * e.vol;
      totVol += e.vol;
      const double ma = rho * e.vol;  // silindirde yanal ek kütle = taşınan akışkan
      double save = prevMa_[idx];
      added(e.p, V3::UnitY(), ma, vr, true);
      prevMa_[idx] = save;
      added(e.p, V3::UnitZ(), ma, vr, true);
      ++idx;
      if (i == 0) {  // burun: eksenel ek kütle (yarım küre yaklaşığı)
        const size_t keep = idx;
        idx = prevMa_.size() - 1;
        added(e.p, V3::UnitX(), rho * 0.5 * 4.0 / 3 * kPi * std::pow(0.038, 3), vr, true);
        idx = keep;
      }
    }
    o.submerged = subVol / totVol;

    // --- ek kütlenin Coriolis terimi (Munk momenti dahil), yalnız gövde
    {
      V6 nu;
      nu << (vb - o.submerged * curB), s.w;
      const V6 pm = MaBody * nu;
      F -= s.w.cross(V3(pm.head<3>()));
      T -= s.w.cross(V3(pm.tail<3>())) + V3(nu.head<3>()).cross(V3(pm.head<3>()));
    }

    o.fluid = F;
    // --- (M + Ma) a = kuvvetler; ek kütle örtük çözülür, bu yüzden kararlıdır
    const MassProps mc = Composite();
    M6 M;
    M.block<3, 3>(0, 0) = mc.m * M3::Identity();
    M.block<3, 3>(0, 3) = -mc.m * Skew(mc.c);
    M.block<3, 3>(3, 0) = mc.m * Skew(mc.c);
    M.block<3, 3>(3, 3) = mc.I;
    V6 rhs;
    const V3 grav = -mc.m * kG * up;
    rhs.head<3>() = F + grav - mc.m * s.w.cross(s.w.cross(mc.c));
    rhs.tail<3>() = T + mc.c.cross(grav) - s.w.cross(mc.I * s.w);
    const V6 a = (M + Ma).ldlt().solve(rhs);
    const V6 fa = Ma * a;
    o.force = R * (F - fa.head<3>());
    o.torque = R * (T - fa.tail<3>());
    o.acc = R * a.head<3>();
    o.alpha = a.tail<3>();
    const V3 va = vb - windB;
    o.airspeed = fAirWet > 0.5 ? 0 : std::max(0.0, va.x());
    o.alphaDeg = std::atan2(-va.z(), va.x()) * 180 / kPi;
    return o;
  }

 private:
  std::vector<double> prevMa_;
  double downwash_ = 0;
};

// Ekransız testler için basit yarı-örtük Euler entegratörü.
inline void Integrate(State &s, const Output &o, double dt) {
  s.v += o.acc * dt;
  s.w += o.alpha * dt;
  s.pos += s.v * dt;
  const double th = s.w.norm() * dt;
  if (th > 1e-12) s.q = (s.q * Quat(Eigen::AngleAxisd(th, s.w.normalized()))).normalized();
}

inline double PitchDeg(const Quat &q) { return std::asin(Clamp((q * V3::UnitX()).z(), -1, 1)) * 180 / kPi; }

}  // namespace dipper
