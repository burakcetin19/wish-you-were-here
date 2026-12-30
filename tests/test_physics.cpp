// Fizik çekirdeğinin elle hesaplanabilen sonuçlarla karşılaştırılması.
#include <iostream>
#include "dipper_core.hpp"
using namespace dipper;
static int fails = 0;
#define CHECK_MSG(cond, msg) do { const bool ok_ = (cond); std::cout << (ok_ ? "  ok   " : "  HATA ") << msg << "\n"; if (!ok_) ++fails; } while (0)

static State Fly(double V, double pitch, double z) {
  State s;
  s.q = Quat(Eigen::AngleAxisd(-pitch * kPi / 180, V3::UnitY()));
  s.v = V3(V, 0, 0);
  s.pos.z() = z;
  return s;
}

int main(int argc, char **argv) {
  const Vehicle veh = Vehicle::Load(argc > 1 ? argv[1] : "models/dipper");
  const double dt = 0.001;
  {
    Dynamics d(veh);
    const auto c = d.Composite();
    std::cout << "Kütle " << c.m << " kg, AM x=" << c.c.x() << " z=" << c.c.z() << "\n";
    CHECK_MSG(c.m > 5 && c.m < 7, "kütle 5-7 kg");
    const Output o = d.Step(Fly(0, 0, -3), {}, dt);
    // Durağan, tamamen batık: yerçekimi + yüzerlik = net kuvvet; F = (M+Ma)a
    CHECK_MSG(std::abs(o.submerged - 1) < 1e-9, "3 m derinlikte tamamen batık");
    CHECK_MSG(o.acc.z() > 0, "pozitif yüzer: bırakılınca yükseliyor");
    Dynamics e(veh);
    const Output a = e.Step(Fly(0, 0, 50), {}, dt);
    CHECK_MSG(std::abs(a.acc.z() + kG) < 0.3, "havada bırakılınca serbest düşme (kanadın hava ek kütlesi ~%2), a=" << a.acc.z());
  }
  std::cout << "Hava: 17 m/s'de denge\n";
  {
    double prevM = 0, trimA = 99, liftAtTrim = 0;
    for (double al = -4; al <= 12; al += 0.5) {
      Dynamics d(veh);
      const State s = Fly(17, al, 50);
      Output o;
      for (int i = 0; i < 5; ++i) o = d.Step(s, {}, dt);
      const auto c = d.Composite();
      const V3 r = s.q * c.c;
      const double M = -(o.torque - r.cross(o.force)).y();  // + burun yukarı, AM'ye göre
      if (al > -4 && prevM > 0 && M <= 0) { trimA = al; liftAtTrim = o.force.z(); }
      if (al == 0 || al == 4 || al == 8) std::cout << "  hücum " << al << " L=" << o.force.z() << " N, D=" << -o.force.x() << " N, My=" << M << "\n";
      prevM = M;
    }
    std::cout << "  kumandasız denge açısı " << trimA << " derece, L=" << liftAtTrim << " N (ağırlık 58.8)\n";
    CHECK_MSG(trimA > -4 && trimA < 10, "boylamasına statik kararlı (dMy/da < 0)");
  }
  std::cout << "Su altı: tam gaz son hızı (katlı kanat)\n";
  {
    Dynamics d(veh);
    d.sweep = veh.sweepMax;
    State s = Fly(0, 0, -5);
    Command c;
    c.sweep = 1;
    c.water = 1;
    for (int i = 0; i < 6000; ++i) {
      const Output o = d.Step(s, c, dt);
      // yalnız ileri hareketi serbest bırak
      s.v.x() += o.acc.x() * dt;
    }
    std::cout << "  " << s.v.x() << " m/s (Dipper prototipi: 3 m/s)\n";
    CHECK_MSG(s.v.x() > 2 && s.v.x() < 4.5, "su altı hızı 2-4.5 m/s");
  }
  std::cout << "Yüzme: kanat açık, 20 s\n";
  {
    Dynamics d(veh);
    State s = Fly(0, 0, 0.1);
    Output o;
    for (int i = 0; i < 20000; ++i) { o = d.Step(s, {}, dt); Integrate(s, o, dt); }
    std::cout << "  z=" << s.pos.z() << " yunuslama=" << PitchDeg(s.q) << " batık=" << o.submerged << " |v|=" << s.v.norm() << "\n";
    CHECK_MSG(std::abs(s.pos.z()) < 0.3 && s.v.norm() < 0.05, "su yüzünde dengeye geliyor");
    CHECK_MSG(std::abs(o.submerged - d.Composite().m / 6.88) < 0.01, "batık hacim x yoğunluk = kütle (Arşimet)");
    CHECK_MSG(std::abs(PitchDeg(s.q)) < 25, "kanat açıkken yaklaşık yatay yüzüyor");
  }
  std::cout << "Sudan çıkış: kuyruk kumandası\n";
  {
    double worst = 1e9, big = 0;
    for (double z = -0.6; z <= 1.2; z += 0.02) {
      double acc[2];
      for (int k : {0, 1}) {
        Dynamics d(veh);
        d.sweep = veh.sweepMax;
        d.air = 1;
        d.stabL = d.stabR = k ? -18 * kPi / 180 : 0;
        State s = Fly(0, 80, z);
        s.v = s.q * V3(2.6, 0, 0);
        Command c;
        c.sweep = c.air = 1;
        c.stabL = c.stabR = k ? -1 : 0;
        acc[k] = -d.Step(s, c, 1e-6).alpha.y();
      }
      // Yalnız kuyruk sudayken (z ~0.2..1.0) kuyruğun ek kütlesi (~araç kütlesi) dönme merkezini
      // kuyruğa taşır; anlık açısal ivme orada ters dönebilir. Gerçek etkidir, sınanmaz.
      if (z < 0.1 || z > 1.1) worst = std::min(worst, acc[1] - acc[0]);
      big = std::max(big, std::abs(acc[1]));
    }
    std::cout << "  burun-yukarı kumandanın en az etkisi " << worst << " rad/s2, tepe " << big << "\n";
    CHECK_MSG(worst > 0, "kuyruk suda ve havada doğru yönde çalışıyor");
    CHECK_MSG(big < 60, "sahte kuvvet sıçraması yok");
  }
  std::cout << "Dalış: 16 m/s, -55 derece, katlı, motorsuz\n";
  for (double h : {0.001, 0.0005}) {
    Dynamics d(veh);
    d.sweep = veh.sweepMax;
    State s = Fly(0, -55, 1.2);
    s.v = s.q * V3(16, 0, 0);
    Command c;
    c.sweep = 1;
    double peak = 0, deep = 0;
    bool finite = true;
    for (int i = 0; i < static_cast<int>(3 / h); ++i) {
      const Output o = d.Step(s, c, h);
      Integrate(s, o, h);
      peak = std::max(peak, (o.acc + V3(0, 0, kG)).norm() / kG);
      deep = std::min(deep, s.pos.z());
      finite = finite && s.pos.allFinite();
    }
    std::cout << "  adım " << h * 1000 << " ms: en derin " << deep << " m, tepe " << peak << " g\n";
    CHECK_MSG(finite && deep < -1 && deep > -8, "sonlu ve makul dalış derinliği");
  }
  std::cout << (fails ? "BAŞARISIZ\n" : "TÜMÜ GEÇTİ\n");
  return fails;
}
