// Guided altitude control for the car-drone vertical lift fixture.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/actuators.pb.h>
#include <gz/common/Console.hh>

namespace car_drone {
class AltitudeControl final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
  gz::sim::Entity model{gz::sim::kNullEntity}, guide{gz::sim::kNullEntity};
  gz::transport::Node node;
  gz::transport::Node::Publisher statePub;
  std::mutex mutex;
  std::optional<double> pending;
  double mass{3.62}, gravity{9.81}, k{3e-6}, maxOmega{2500};
  double target{0}, reference{0}, integral{0}, settled{0}, lastPublish{-1};
  int phase{0}; // 0=grounded, 1=takeoff/height-change, 2=hold, 3=landing
  bool valid{false};
 public:
  void Configure(const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &) override {
    model = _entity;
    guide = gz::sim::Model(model).JointByName(_ecm, "vertical_test_guide");
    if (guide == gz::sim::kNullEntity) {
      gzerr << "AltitudeControl requires the guided lift fixture.\n"; return;
    }
    mass = _sdf->Get<double>("mass", mass).first;
    k = _sdf->Get<double>("motor_constant", k).first;
    maxOmega = _sdf->Get<double>("max_rot_velocity", maxOmega).first;
    if (!std::isfinite(mass) || mass <= 0 || !std::isfinite(k) || k <= 0 ||
        !std::isfinite(maxOmega) || maxOmega <= 0) return;
    if (!_ecm.Component<gz::sim::components::JointPosition>(guide))
      _ecm.CreateComponent(guide, gz::sim::components::JointPosition());
    if (!_ecm.Component<gz::sim::components::JointVelocity>(guide))
      _ecm.CreateComponent(guide, gz::sim::components::JointVelocity());
    SetMotors(_ecm, 0);
    statePub = node.Advertise<gz::msgs::Double_V>("/car_drone/altitude/state");
    node.Subscribe("/car_drone/altitude/target", &AltitudeControl::OnTarget, this);
    valid = true;
  }
  void OnTarget(const gz::msgs::Double &_msg) {
    const double height = _msg.data();
    if (!std::isfinite(height) || height < 0 || height > 1.7) return;
    if (height > 0 && height < .1) return;
    std::lock_guard<std::mutex> guard(mutex);
    pending = height;
  }
  void SetMotors(gz::sim::EntityComponentManager &_ecm, double omega) {
    gz::msgs::Actuators msg;
    for (int i=0; i<4; ++i) msg.add_velocity(omega);
    auto *actuators = _ecm.Component<gz::sim::components::Actuators>(model);
    if (actuators) actuators->Data() = msg;
    else _ecm.CreateComponent(model, gz::sim::components::Actuators(msg));
  }
  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override {
    if (!valid || _info.paused) return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (dt <= 0 || dt > .1) {
      phase=0; target=reference=integral=settled=0; lastPublish=-1;
      { std::lock_guard<std::mutex> guard(mutex); pending.reset(); }
      SetMotors(_ecm, 0); return;
    }
    const auto *pos = _ecm.Component<gz::sim::components::JointPosition>(guide);
    const auto *vel = _ecm.Component<gz::sim::components::JointVelocity>(guide);
    if (!pos || !vel || pos->Data().empty() || vel->Data().empty()) {
      SetMotors(_ecm, 0); return;
    }
    const double h = pos->Data()[0], vz = vel->Data()[0];
    if (!std::isfinite(h) || !std::isfinite(vz)) { SetMotors(_ecm, 0); return; }
    {
      std::lock_guard<std::mutex> guard(mutex);
      if (pending) {
        const double requested = *pending; pending.reset();
        if (std::abs(requested-target) > 1e-8 || phase == 0) {
          target=requested; reference=std::clamp(h, 0.0, 1.7);
          integral=settled=0;
          phase = target == 0 ? 3 : 1;
        }
      }
    }
    double omega=0;
    if (phase != 0) {
      const double before=reference;
      const double maxRate = phase == 3 ? (h < .15 ? .07 : .2) : .3;
      reference += std::clamp(target-reference, -maxRate*dt, maxRate*dt);
      double desiredVz=(reference-before)/dt;
      if (phase == 3 && reference < .001) desiredVz=-.07;
      const double error=reference-h;
      const double rawAcceleration=4*error+4*(desiredVz-vz)+.8*integral;
      // Integrate only away from saturation; clear integral during landing.
      if (phase == 3) integral=0;
      else if (std::abs(rawAcceleration)<3) integral=std::clamp(integral+error*dt,-1.0,1.0);
      const double acceleration=std::clamp(rawAcceleration,-3.0,3.0);
      const double totalThrust=mass*(gravity+acceleration);
      omega=std::clamp(std::sqrt(std::max(0.0,totalThrust)/(4*k)),0.0,maxOmega);
      if (phase == 3) {
        settled = h < .008 && std::abs(vz)<.08 ? settled+dt : 0;
        if (settled>.4) { phase=0; omega=0; target=reference=integral=settled=0; }
      } else {
        settled = std::abs(h-target)<.04 && std::abs(vz)<.06 ? settled+dt : 0;
        if (settled>1) phase=2;
      }
    }
    SetMotors(_ecm, omega);
    if (now-lastPublish >= .1 || lastPublish < 0) {
      gz::msgs::Double_V msg;
      for (double value : {now,h,target,reference,vz,omega*60/(2*3.141592653589793),double(phase)})
        msg.add_data(value);
      statePub.Publish(msg); lastPublish=now;
    }
  }
};
}
GZ_ADD_PLUGIN(car_drone::AltitudeControl, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
