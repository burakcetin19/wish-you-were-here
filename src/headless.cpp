// Gazebo olmadan aynı fizik + ArduPlane SITL. Hızlı deneme ve otomatik test için.
//   dipper_headless --model models/dipper --log run/telemetri.csv [--time 300]
#include <iostream>
#include "ardupilot_json.hpp"
#include "telemetry.hpp"
using namespace dipper;

int main(int argc, char **argv) {
  std::string model = "models/dipper", log;
  double tEnd = 1e9, seabed = -12;
  int port = 9002;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string a = argv[i];
    if (a == "--model") model = argv[i + 1];
    else if (a == "--log") log = argv[i + 1];
    else if (a == "--time") tEnd = std::stod(argv[i + 1]);
    else if (a == "--port") port = std::stoi(argv[i + 1]);
    else { std::cerr << "bilinmeyen seçenek: " << a << "\n"; return 2; }
  }
  try {
    Dynamics d(Vehicle::Load(model));
    ArduPilotJson ap(port);
    CsvLog csv(log);
    State s;
    s.pos.z() = 0.0;
    s.q = Quat(Eigen::AngleAxisd(kPi / 2, V3::UnitZ()));  // kuzeye
    const double dt = 0.001;
    std::cout << "SITL bekleniyor (UDP " << port << ")..." << std::endl;
    while (!ap.connected) ap.Receive();
    std::cout << "SITL bağlandı" << std::endl;
    Command c;
    double t = 0;
    int lost = 0;
    while (t < tEnd) {
      const Output o = d.Step(s, c, dt);
      Integrate(s, o, dt);
      if (s.pos.z() < seabed + 0.1) { s.pos.z() = seabed + 0.1; s.v.z() = std::max(0.0, s.v.z()); }
      if (!s.pos.allFinite() || !s.v.allFinite()) { std::cerr << "HATA: sayısal ıraksama t=" << t << "\n"; return 3; }
      t += dt;
      csv.Add(t, s, o, d, (o.acc + V3(0, 0, kG)).norm() / kG);
      ap.Send(MakeSensors(t, s, o.acc, o.airspeed, seabed));
      if (!ap.Receive()) { if (++lost > 3) { std::cout << "SITL kapandı\n"; break; } ap.connected = true; continue; }
      lost = 0;
      c = ap.ToCommand();
    }
  } catch (const std::exception &e) { std::cerr << "HATA: " << e.what() << "\n"; return 1; }
  return 0;
}
