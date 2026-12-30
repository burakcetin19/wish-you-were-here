// Gazebo Harmonic (gz-sim8) sistemi: fizik çekirdeğini modele uygular, ArduPlane SITL'e bağlar,
// eklemleri çevirir ve takip kamerasını taşır.
#include <cstdlib>
#include <gz/common/Console.hh>
#include <gz/msgs/clock.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/PoseCmd.hh>
#include <gz/transport/Node.hh>
#include <map>
#include <memory>
#include <optional>
#include "ardupilot_json.hpp"
#include "telemetry.hpp"

namespace dipper {
using namespace gz;

class DipperPlugin : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate {
 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override {
    model_ = sim::Model(entity);
    std::string file = common::absPath(sim::asFullPath("vehicle.params", model_.SourceFilePath(ecm)));
    try {
      dyn_ = std::make_unique<Dynamics>(Vehicle::Load(common::parentPath(file)));
      ap_ = std::make_unique<ArduPilotJson>(sdf->Get<int>("fdm_port", 9002).first);
    } catch (const std::exception &e) {
      gzerr << "[Dipper] " << e.what() << std::endl;
      dyn_.reset();
      return;
    }
    seabed_ = sdf->Get<double>("seabed_z", -12.0).first;
    chaseName_ = sdf->Get<std::string>("chase_model", "").first;
    link_ = sim::Link(model_.LinkByName(ecm, "base_link"));
    link_.EnableVelocityChecks(ecm, true);
    for (const char *n : {"kanat_sag", "kanat_sol", "kanatcik_sag", "kanatcik_sol", "kuyruk_sag", "kuyruk_sol",
                          "dumen", "nozul", "gobek", "pala_1", "pala_2", "su_pervanesi"}) {
      sim::Joint j(model_.JointByName(ecm, std::string(n) + "_joint"));
      if (!j.Valid(ecm)) { gzerr << "[Dipper] eklem yok: " << n << std::endl; continue; }
      j.EnablePositionCheck(ecm, true);
      joints_[n] = j;
    }
    clock_ = node_.Advertise<msgs::Clock>("/dipper/saat");
    const char *log = std::getenv("DIPPER_LOG");
    csv_ = std::make_unique<CsvLog>(log ? log : "");
    gzmsg << "[Dipper] hazır, SITL bekleniyor" << std::endl;
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
    if (!dyn_ || info.paused) return;
    const double dt = std::chrono::duration<double>(info.dt).count();
    const double t = std::chrono::duration<double>(info.simTime).count();
    if (dt <= 0) return;
    if (t - clockT_ > 0.0095) {  // ROS 2 için /clock; 1000 Hz'lik asıl saat Python node'larını boğar
      clockT_ = t;
      msgs::Clock m;
      const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
      m.mutable_sim()->set_sec(ns / 1000000000);
      m.mutable_sim()->set_nsec(ns % 1000000000);
      clock_.Publish(m);
    }
    const auto pose = link_.WorldPose(ecm);
    const auto vel = link_.WorldLinearVelocity(ecm);
    const auto omg = link_.WorldAngularVelocity(ecm);
    if (!pose || !vel || !omg) return;

    State s;
    s.pos = V3(pose->Pos().X(), pose->Pos().Y(), pose->Pos().Z());
    s.q = Quat(pose->Rot().W(), pose->Rot().X(), pose->Rot().Y(), pose->Rot().Z());
    s.v = V3(vel->X(), vel->Y(), vel->Z());
    s.w = s.q.conjugate() * V3(omg->X(), omg->Y(), omg->Z());

    // Bir önceki adımın gerçek ivmesi (temas kuvvetleri dahil)
    const V3 acc = prevV_ ? V3((s.v - *prevV_) / dt) : V3(0, 0, -kG);
    prevV_ = s.v;
    if (ap_->connected) ap_->Send(MakeSensors(t, s, acc, airspeed_, seabed_));
    const bool was = ap_->connected;
    if (ap_->Receive()) {
      cmd_ = ap_->ToCommand();
      if (!was) gzmsg << "[Dipper] ArduPlane SITL bağlandı" << std::endl;
    } else if (was) {
      gzwarn << "[Dipper] SITL bağlantısı kesildi; kumandalar nötr" << std::endl;
      cmd_ = Command();
    }

    const Output o = dyn_->Step(s, cmd_, dt);
    airspeed_ = o.airspeed;
    link_.AddWorldWrench(ecm, {o.force.x(), o.force.y(), o.force.z()}, {o.torque.x(), o.torque.y(), o.torque.z()});
    csv_->Add(t, s, o, *dyn_, (acc + V3(0, 0, kG)).norm() / kG);
    DriveJoints(ecm, dt, o);
    MoveChase(ecm, s, dt);
  }

 private:
  void Track(sim::EntityComponentManager &ecm, const char *n, double target, double dt, double vmax = 12) {
    auto it = joints_.find(n);
    if (it == joints_.end()) return;
    const auto p = it->second.Position(ecm);
    const double cur = (p && !p->empty()) ? (*p)[0] : 0;
    it->second.SetVelocity(ecm, {Clamp((target - cur) / std::max(8 * dt, 0.004), -vmax, vmax)});
  }

  void DriveJoints(sim::EntityComponentManager &ecm, double dt, const Output &o) {
    const auto &d = *dyn_;
    Track(ecm, "kanat_sag", -d.sweep, dt);
    Track(ecm, "kanat_sol", d.sweep, dt);
    // +y etrafında + dönüş firar kenarını yukarı kaldırır (kenar -x'te)
    Track(ecm, "kanatcik_sag", d.ail, dt);
    Track(ecm, "kanatcik_sol", -d.ail, dt);
    Track(ecm, "kuyruk_sag", -d.stabR, dt);
    Track(ecm, "kuyruk_sol", -d.stabL, dt);
    Track(ecm, "dumen", d.rud, dt);
    Track(ecm, "nozul", -d.noz, dt);
    // Palalar motor dururken veya suda geriye katlanır. Dönüş hızı göz için yavaşlatılmıştır.
    const bool spin = d.air > 0.03;
    fold_ += Clamp((spin ? 0.0 : 1.08) - fold_, -4 * dt, 4 * dt);
    Track(ecm, "pala_1", -fold_, dt);
    Track(ecm, "pala_2", fold_, dt);
    if (joints_.count("gobek")) joints_["gobek"].SetVelocity(ecm, {spin ? 25 + 45 * d.air : 0.0});
    if (joints_.count("su_pervanesi")) joints_["su_pervanesi"].SetVelocity(ecm, {-60 * d.water});
    (void)o;
  }

  // Ufku düz tutan takip kamerası: aracın yanından ve arkasından izler.
  void MoveChase(sim::EntityComponentManager &ecm, const State &s, double dt) {
    if (chaseName_.empty()) return;
    if (chase_ == sim::kNullEntity) {
      chase_ = ecm.EntityByComponents(sim::components::Name(chaseName_), sim::components::Model());
      if (chase_ == sim::kNullEntity) return;
      camP_ = s.pos + V3(-3, -3.5, 1);
      head_ = 0;
    }
    const V3 fwd = s.q * V3::UnitX();
    const double hor = std::hypot(fwd.x(), fwd.y());
    if (hor > 0.35) {
      double e = std::remainder(std::atan2(fwd.y(), fwd.x()) - head_, 2 * kPi);
      head_ += e * std::min(1.0, dt * 0.8);
    }
    const double a = head_ + 2.35;  // arkadan ve soldan
    const double dist = s.pos.z() < 0.3 ? 3.6 : 5.5;
    distF_ += (dist - distF_) * std::min(1.0, dt * 0.8);
    V3 want = s.pos + V3(distF_ * std::cos(a), distF_ * std::sin(a), 0.22 * distF_);
    // Su yüzeyi tam mercek hizasında kalmasın: araçla aynı tarafta dur
    if (s.pos.z() < -0.6) want.z() = std::min(want.z(), -0.35);
    want.z() = std::max(want.z(), seabed_ + 0.5);
    camP_ += (want - camP_) * std::min(1.0, dt * 3.0) + s.v * dt * 0.75;
    const V3 look = s.pos - camP_;
    const double yaw = std::atan2(look.y(), look.x()), pit = -std::atan2(look.z(), std::hypot(look.x(), look.y()));
    const math::Pose3d p(camP_.x(), camP_.y(), camP_.z(), 0, pit, yaw);
    ecm.SetComponentData<sim::components::WorldPoseCmd>(chase_, p);
    ecm.SetChanged(chase_, sim::components::WorldPoseCmd::typeId, sim::ComponentState::OneTimeChange);
  }

  sim::Model model_{sim::kNullEntity};
  sim::Link link_{sim::kNullEntity};
  std::map<std::string, sim::Joint> joints_;
  std::unique_ptr<Dynamics> dyn_;
  std::unique_ptr<ArduPilotJson> ap_;
  std::unique_ptr<CsvLog> csv_;
  Command cmd_;
  std::optional<V3> prevV_;
  double airspeed_ = 0, seabed_ = -12, fold_ = 1.08;
  std::string chaseName_;
  sim::Entity chase_{sim::kNullEntity};
  V3 camP_ = V3::Zero();
  double head_ = 0, distF_ = 4;
  transport::Node node_;
  transport::Node::Publisher clock_;
  double clockT_ = -1;
};
}  // namespace dipper

GZ_ADD_PLUGIN(dipper::DipperPlugin, gz::sim::System, dipper::DipperPlugin::ISystemConfigure,
              dipper::DipperPlugin::ISystemPreUpdate)
