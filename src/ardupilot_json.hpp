// ArduPilot SITL "JSON" arayüzü (UDP): PWM alır, araç durumunu JSON olarak yollar. Kilitli adım.
// Protokol: ardupilot/libraries/SITL/examples/JSON/readme.md
#pragma once
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include "dipper_core.hpp"

namespace dipper {

struct SensorState {
  double t;
  V3 gyroFrd, accFrd, posNed, velNed;
  Quat qNedFrd;
  double airspeed;
  double range;  // aşağı bakan sonar, m
};

class ArduPilotJson {
 public:
  explicit ArduPilotJson(int port) {
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    int one = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(static_cast<uint16_t>(port));
    if (bind(fd_, reinterpret_cast<sockaddr *>(&a), sizeof a) < 0) {
      close(fd_);
      throw std::runtime_error("UDP " + std::to_string(port) + " açılamadı (başka bir simülasyon açık mı?)");
    }
  }
  ~ArduPilotJson() { if (fd_ >= 0) close(fd_); }
  ArduPilotJson(const ArduPilotJson &) = delete;

  bool connected = false;
  bool restarted = false;  // SITL yeniden başladı
  uint16_t pwm[16] = {0};

  // Bağlıysa yeni PWM gelene kadar bekler (kilitli adım); değilse hemen döner.
  bool Receive() {
    timeval tv{connected ? 2 : 0, connected ? 0 : 1};
    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    uint8_t buf[256];
    bool got = false;
    restarted = false;
    for (;;) {
      socklen_t len = sizeof peer_;
      const ssize_t n = recvfrom(fd_, buf, sizeof buf, got ? MSG_DONTWAIT : 0, reinterpret_cast<sockaddr *>(&peer_), &len);
      if (n < 0) break;
      uint16_t magic;
      std::memcpy(&magic, buf, 2);
      if ((magic != 18458 || n < 40) && (magic != 29569 || n < 72)) continue;
      uint32_t frame;
      std::memcpy(&frame, buf + 4, 4);
      if (connected && frame < frame_) restarted = true;
      frame_ = frame;
      std::memcpy(pwm, buf + 8, sizeof pwm);
      got = true;
    }
    connected = got;
    return got;
  }

  void Send(const SensorState &s) {
    if (!connected) return;
    char b[1024];
    const int n = std::snprintf(b, sizeof b,
        "\n{\"timestamp\":%.6f,\"imu\":{\"gyro\":[%.7f,%.7f,%.7f],\"accel_body\":[%.6f,%.6f,%.6f]},"
        "\"position\":[%.5f,%.5f,%.5f],\"quaternion\":[%.8f,%.8f,%.8f,%.8f],\"velocity\":[%.5f,%.5f,%.5f],"
        "\"airspeed\":%.4f,\"rng_1\":%.3f}\n",
        s.t, s.gyroFrd.x(), s.gyroFrd.y(), s.gyroFrd.z(), s.accFrd.x(), s.accFrd.y(), s.accFrd.z(),
        s.posNed.x(), s.posNed.y(), s.posNed.z(), s.qNedFrd.w(), s.qNedFrd.x(), s.qNedFrd.y(), s.qNedFrd.z(),
        s.velNed.x(), s.velNed.y(), s.velNed.z(), s.airspeed, s.range);
    sendto(fd_, b, static_cast<size_t>(n), 0, reinterpret_cast<sockaddr *>(&peer_), sizeof peer_);
  }

  // Servo çıkışları -> fiziksel komut. Kanal sırası ardupilot/dipper.param ile aynıdır.
  Command ToCommand() const {
    auto bi = [&](int ch) { return pwm[ch - 1] < 800 ? 0.0 : Clamp((pwm[ch - 1] - 1500) / 500.0, -1, 1); };
    auto uni = [&](int ch) { return pwm[ch - 1] < 800 ? 0.0 : Clamp((pwm[ch - 1] - 1000) / 1000.0, 0, 1); };
    Command c;
    c.ail = bi(1);
    c.stabL = bi(2);
    c.air = uni(3);
    c.stabR = bi(4);
    c.rud = bi(5);
    c.sweep = uni(6);
    c.water = uni(7);
    return c;
  }

 private:
  int fd_ = -1;
  sockaddr_in peer_{};
  uint32_t frame_ = 0;
};

// ENU/FLU -> NED/FRD. acc: gövde orijininin dünya ivmesi (yerçekimi hariç hareket ivmesi)
inline SensorState MakeSensors(double t, const State &s, const V3 &acc, double airspeed, double seabedZ) {
  auto ned = [](const V3 &v) { return V3(v.y(), v.x(), -v.z()); };
  auto frd = [](const V3 &v) { return V3(v.x(), -v.y(), -v.z()); };
  static const Quat qNE(0, std::sqrt(0.5), std::sqrt(0.5), 0);
  static const Quat qFlip(0, 1, 0, 0);
  SensorState o;
  o.t = t;
  o.gyroFrd = frd(s.w);
  o.accFrd = frd(s.q.conjugate() * (acc + V3(0, 0, kG)));
  o.posNed = ned(s.pos);
  o.velNed = ned(s.v);
  o.qNedFrd = (qNE * s.q * qFlip).normalized();
  o.airspeed = airspeed;
  const double down = -(s.q * V3(0, 0, -1)).z();
  o.range = (s.pos.z() < 0 && down > 0.5) ? (s.pos.z() - seabedZ) / down : 60.0;
  return o;
}

}  // namespace dipper
