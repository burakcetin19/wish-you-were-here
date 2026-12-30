#pragma once
#include <cstdio>
#include <deque>
#include <string>
#include "dipper_core.hpp"
namespace dipper {
// 50 Hz CSV kaydı; tools/plot_log.py bunu çizer.
class CsvLog {
 public:
  explicit CsvLog(const std::string &path) {
    if (!path.empty()) f_ = std::fopen(path.c_str(), "w");
    if (f_) std::fprintf(f_, "t,x,y,z,v,airspeed,roll,pitch,yaw,sweep_deg,thrust_air,thrust_water,submerged,"
                             "acc_g,slam,alpha,ail,stabL,stabR,rud,noz\n");
  }
  ~CsvLog() { if (f_) std::fclose(f_); }
  void Add(double t, const State &s, const Output &o, const Dynamics &d, double accG) {
    // Yük, 10 ms ortalamasının tepesidir: tek adımlık çarpma sıçramalarını gövde de ivmeölçer de görmez
    win_.emplace_back(t, accG);
    sum_ += accG;
    while (win_.front().first < t - 0.01) { sum_ -= win_.front().second; win_.pop_front(); }
    peak_ = std::max(peak_, sum_ / win_.size());
    slam_ = std::max(slam_, o.slam);
    if (!f_ || t < next_) return;
    next_ = t + 0.02;
    const M3 R = s.q.toRotationMatrix();
    const double k = 180 / kPi;
    std::fprintf(f_, "%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.3f,%.2f,%.1f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f\n",
                 t, s.pos.x(), s.pos.y(), s.pos.z(), s.v.norm(), o.airspeed, std::atan2(R(2, 1), R(2, 2)) * k,
                 PitchDeg(s.q), std::fmod(450 - std::atan2(R(1, 0), R(0, 0)) * k, 360), d.sweep * k, o.thrustAir,
                 o.thrustWater, o.submerged, peak_, slam_, o.alphaDeg, d.ail * k, d.stabL * k, d.stabR * k, d.rud * k, d.noz * k);
    peak_ = slam_ = 0;
    std::fflush(f_);
  }
 private:
  std::FILE *f_ = nullptr;
  std::deque<std::pair<double, double>> win_;
  double next_ = 0, peak_ = 0, slam_ = 0, sum_ = 0;
};
}  // namespace dipper
