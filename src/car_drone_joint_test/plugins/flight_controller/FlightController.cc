// INAV-like flight-controller model for the car-drone (stands in for the SpeedyBee F7 V3 + INAV).
//
// Input  /car_drone/fc/command  gz.msgs.Double_V  [roll rad, pitch rad, yaw_rate rad/s, climb_rate m/s]
//        /car_drone/fc/arm      gz.msgs.Boolean   true = arm, false = disarm (motors off)
// Output motor speeds (rad/s, order LF LR RF RR) written to the model's Actuators component,
//        which the MulticopterMotorModel systems read.
// State  /car_drone/fc/state    gz.msgs.Double_V  (see PublishState for the field order)
//
// Loops (like INAV ANGLE + ALTHOLD): angle -> rate setpoint -> rate PID -> torque;
// climb-rate command with height hold -> vertical-speed PI -> thrust; mixer -> 4 motor speeds.
// Version 1 uses simulator truth for attitude/height (no IMU/baro estimation yet).
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <string>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointType.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/actuators.pb.h>
#include <gz/common/Console.hh>

namespace car_drone {
class FlightController final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
  // --- entities and transport
  gz::sim::Entity model{gz::sim::kNullEntity};
  gz::sim::Entity base{gz::sim::kNullEntity};
  std::array<gz::sim::Entity, 2> tiltJoints{gz::sim::kNullEntity, gz::sim::kNullEntity};
  gz::transport::Node node;
  gz::transport::Node::Publisher statePub;
  std::mutex mutex;

  // --- robot parameters (from SDF, written by build.py)
  double mass{3.8}, gravity{9.81}, k{6.9e-6}, momentConst{0.0174};
  double maxOmega{1785}, idleOmega{180};
  double ixx{0.09}, iyy{0.045}, izz{0.13};
  std::array<double, 4> rx{0.13, -0.13, 0.13, -0.13}, ry{0.225, 0.225, -0.225, -0.225};
  std::array<double, 4> spin{-1, 1, 1, -1};   // ccw -> -1 (reaction torque -c*F)
  double ainv[4][4]{};                          // inverse allocation matrix

  // --- controller gains and limits
  double maxAngle{0.5236}, maxRate{3.84}, maxYawRate{1.571}, maxClimb{2.0};
  double kAngle{4}, kpRP{18}, kiRP{6}, kdRP{0.3}, iRateMax{0.5}, kpY{8}, kiY{2};
  double kpZ{1.5}, kpVz{4}, kiVz{2}, iVzMax{2}, maxAcc{4}, zrefLead{0.5};
  double cmdTimeout{0.5}, minTiltToArm{1.4};

  // --- state
  bool valid{false}, armed{false}, everArmed{false}, haveZ0{false};
  double z0{0}, zref{0}, ivz{0}, lastCmdTime{-1}, lastPublish{-1}, now{0};
  std::array<double, 3> ir{0, 0, 0}, prevRate{0, 0, 0};
  std::array<double, 4> cmd{0, 0, 0, 0};       // roll, pitch, yaw rate, climb
  std::optional<std::array<double, 4>> pendingCmd;
  std::optional<bool> pendingArm;
  int phase{0};                                  // 0 disarmed, 1 ground idle, 2 flying, 3 failsafe hover

  template <typename T>
  static T Param(const std::shared_ptr<const sdf::Element> &_sdf, const std::string &_name, T _def) {
    return _sdf->Get<T>(_name, _def).first;
  }

  static bool Invert4(const double a[4][4], double inv[4][4]) {
    double m[4][8];
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 8; ++j) m[i][j] = j < 4 ? a[i][j] : (j - 4 == i ? 1.0 : 0.0);
    for (int c = 0; c < 4; ++c) {
      int p = c;
      for (int r = c + 1; r < 4; ++r) if (std::abs(m[r][c]) > std::abs(m[p][c])) p = r;
      if (std::abs(m[p][c]) < 1e-12) return false;
      for (int j = 0; j < 8; ++j) std::swap(m[c][j], m[p][j]);
      const double d = m[c][c];
      for (int j = 0; j < 8; ++j) m[c][j] /= d;
      for (int r = 0; r < 4; ++r) {
        if (r == c) continue;
        const double f = m[r][c];
        for (int j = 0; j < 8; ++j) m[r][j] -= f * m[c][j];
      }
    }
    for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) inv[i][j] = m[i][j + 4];
    return true;
  }

 public:
  void Configure(const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &) override {
    model = _entity;
    gz::sim::Model mdl(model);
    base = mdl.LinkByName(_ecm, Param<std::string>(_sdf, "base_link", "base_link"));
    if (base == gz::sim::kNullEntity) { gzerr << "FlightController: base link not found.\n"; return; }
    gz::sim::Link(base).EnableVelocityChecks(_ecm, true);

    mass = Param(_sdf, "mass", mass);           k = Param(_sdf, "motor_constant", k);
    momentConst = Param(_sdf, "moment_constant", momentConst);
    maxOmega = Param(_sdf, "max_rot_velocity", maxOmega);
    idleOmega = Param(_sdf, "idle_rot_velocity", idleOmega);
    ixx = Param(_sdf, "ixx", ixx); iyy = Param(_sdf, "iyy", iyy); izz = Param(_sdf, "izz", izz);
    const char *names[4] = {"lf", "lr", "rf", "rr"};
    for (int i = 0; i < 4; ++i) {
      rx[i] = Param(_sdf, std::string("rotor_") + names[i] + "_x", rx[i]);
      ry[i] = Param(_sdf, std::string("rotor_") + names[i] + "_y", ry[i]);
      spin[i] = Param(_sdf, std::string("rotor_") + names[i] + "_spin", spin[i]);
    }
    maxAngle = Param(_sdf, "max_angle", maxAngle);   maxRate = Param(_sdf, "max_rate", maxRate);
    maxYawRate = Param(_sdf, "max_yaw_rate", maxYawRate); maxClimb = Param(_sdf, "max_climb", maxClimb);
    kAngle = Param(_sdf, "k_angle", kAngle); kpRP = Param(_sdf, "kp_rp", kpRP);
    kiRP = Param(_sdf, "ki_rp", kiRP); kdRP = Param(_sdf, "kd_rp", kdRP);
    iRateMax = Param(_sdf, "i_rate_max", iRateMax); kpY = Param(_sdf, "kp_y", kpY); kiY = Param(_sdf, "ki_y", kiY);
    kpZ = Param(_sdf, "kp_z", kpZ); kpVz = Param(_sdf, "kp_vz", kpVz); kiVz = Param(_sdf, "ki_vz", kiVz);
    iVzMax = Param(_sdf, "i_vz_max", iVzMax); maxAcc = Param(_sdf, "max_acc", maxAcc);
    zrefLead = Param(_sdf, "zref_lead", zrefLead);
    cmdTimeout = Param(_sdf, "command_timeout", cmdTimeout);
    minTiltToArm = Param(_sdf, "min_tilt_to_arm", minTiltToArm);

    if (!(mass > 0 && k > 0 && maxOmega > 0 && ixx > 0 && iyy > 0 && izz > 0)) {
      gzerr << "FlightController: invalid parameters.\n"; return;
    }
    double a[4][4];
    for (int i = 0; i < 4; ++i) {
      a[0][i] = 1.0; a[1][i] = ry[i]; a[2][i] = -rx[i]; a[3][i] = spin[i] * momentConst;
    }
    if (!Invert4(a, ainv)) { gzerr << "FlightController: rotor layout not invertible.\n"; return; }

    const char *tilts[2] = {"left_tilt_joint", "right_tilt_joint"};
    for (int i = 0; i < 2; ++i) {
      tiltJoints[i] = mdl.JointByName(_ecm, tilts[i]);
      const auto *type = tiltJoints[i] == gz::sim::kNullEntity ? nullptr :
          _ecm.Component<gz::sim::components::JointType>(tiltJoints[i]);
      if (type && type->Data() == sdf::JointType::FIXED)
        tiltJoints[i] = gz::sim::kNullEntity;           // drone-locked model: pods always unfolded
      if (tiltJoints[i] != gz::sim::kNullEntity &&
          !_ecm.Component<gz::sim::components::JointPosition>(tiltJoints[i]))
        _ecm.CreateComponent(tiltJoints[i], gz::sim::components::JointPosition());
    }
    statePub = node.Advertise<gz::msgs::Double_V>("/car_drone/fc/state");
    node.Subscribe("/car_drone/fc/command", &FlightController::OnCommand, this);
    node.Subscribe("/car_drone/fc/arm", &FlightController::OnArm, this);
    valid = true;
    gzmsg << "FlightController ready (disarmed). Mass " << mass << " kg.\n";
  }

  void OnCommand(const gz::msgs::Double_V &_msg) {
    if (_msg.data_size() < 4) return;
    std::array<double, 4> c{};
    for (int i = 0; i < 4; ++i) { c[i] = _msg.data(i); if (!std::isfinite(c[i])) return; }
    std::lock_guard<std::mutex> guard(mutex);
    pendingCmd = c;
  }

  void OnArm(const gz::msgs::Boolean &_msg) {
    std::lock_guard<std::mutex> guard(mutex);
    pendingArm = _msg.data();
  }

  void SetMotors(gz::sim::EntityComponentManager &_ecm, const std::array<double, 4> &_w) {
    gz::msgs::Actuators msg;
    for (double w : _w) msg.add_velocity(w);
    auto *actuators = _ecm.Component<gz::sim::components::Actuators>(model);
    if (actuators) actuators->Data() = msg;
    else _ecm.CreateComponent(model, gz::sim::components::Actuators(msg));
  }

  bool PodsUnfolded(gz::sim::EntityComponentManager &_ecm) {
    for (auto j : tiltJoints) {
      if (j == gz::sim::kNullEntity) continue;           // fixed (drone-locked) model
      const auto *p = _ecm.Component<gz::sim::components::JointPosition>(j);
      if (!p || p->Data().empty() || p->Data()[0] < minTiltToArm) return false;
    }
    return true;
  }

  void ResetIntegrators(double _z) {
    ir = {0, 0, 0}; ivz = 0; zref = _z; prevRate = {0, 0, 0};
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override {
    if (!valid || _info.paused) return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    now = std::chrono::duration<double>(_info.simTime).count();
    if (dt <= 0 || dt > 0.1) { armed = false; phase = 0; haveZ0 = false; lastCmdTime = -1; return; }

    gz::sim::Link link(base);
    const auto pose = link.WorldPose(_ecm);
    const auto wWorld = link.WorldAngularVelocity(_ecm);
    const auto vWorld = link.WorldLinearVelocity(_ecm);
    if (!pose || !wWorld || !vWorld) return;
    const double z = pose->Pos().Z();
    if (!haveZ0) { z0 = z; haveZ0 = true; }
    const double vz = vWorld->Z();
    const double roll = pose->Rot().Roll(), pitch = pose->Rot().Pitch(), yaw = pose->Rot().Yaw();
    const gz::math::Vector3d wb = pose->Rot().Inverse().RotateVector(*wWorld);
    const std::array<double, 3> rate{wb.X(), wb.Y(), wb.Z()};

    // --- inputs (height is measured from where the robot was armed)
    {
      std::lock_guard<std::mutex> guard(mutex);
      if (pendingArm) {
        if (*pendingArm && !armed) {
          if (PodsUnfolded(_ecm)) {
            z0 = z; armed = true; everArmed = true; ResetIntegrators(0.0); phase = 1;
            gzmsg << "FlightController: ARMED\n";
          } else {
            gzwarn << "FlightController: refusing to arm - unfold the pods first (robot.py drone).\n";
          }
        } else if (!*pendingArm && armed) {
          armed = false; phase = 0; gzmsg << "FlightController: DISARMED\n";
        }
        pendingArm.reset();
      }
      if (pendingCmd) { cmd = *pendingCmd; lastCmdTime = now; pendingCmd.reset(); }
    }

    const double h = z - z0;
    std::array<double, 4> omega{0, 0, 0, 0};
    if (armed) {
      double rc = std::clamp(cmd[0], -maxAngle, maxAngle);
      double pc = std::clamp(cmd[1], -maxAngle, maxAngle);
      double yrc = std::clamp(cmd[2], -maxYawRate, maxYawRate);
      double cc = std::clamp(cmd[3], -maxClimb, maxClimb);
      const bool timedOut = lastCmdTime < 0 || now - lastCmdTime > cmdTimeout;
      if (timedOut) { rc = pc = yrc = cc = 0; }       // failsafe: level hover, hold height

      const bool onGround = h < 0.03 && cc <= 0.0 && vz > -0.05;
      if (onGround) {
        phase = 1;
        ResetIntegrators(h);
        omega.fill(idleOmega);
      } else {
        phase = timedOut ? 3 : 2;
        // angle loop -> rate setpoints
        std::array<double, 3> rd{kAngle * (rc - roll), kAngle * (pc - pitch), yrc};
        rd[0] = std::clamp(rd[0], -maxRate, maxRate);
        rd[1] = std::clamp(rd[1], -maxRate, maxRate);
        // rate loop (PI on error, D on measurement), torque = inertia * alpha
        const std::array<double, 3> kp{kpRP, kpRP, kpY}, ki{kiRP, kiRP, kiY}, kd{kdRP, kdRP, 0.0};
        const std::array<double, 3> inertia{ixx, iyy, izz};
        std::array<double, 3> tau{};
        for (int i = 0; i < 3; ++i) {
          const double e = rd[i] - rate[i];
          const double dRate = (rate[i] - prevRate[i]) / dt;
          ir[i] = std::clamp(ir[i] + e * dt, -iRateMax, iRateMax);
          tau[i] = inertia[i] * (kp[i] * e + ki[i] * ir[i] - kd[i] * dRate);
          prevRate[i] = rate[i];
        }
        // altitude: climb-rate command with height hold
        zref = std::clamp(zref + cc * dt, h - zrefLead, h + zrefLead);
        const double vzTarget = cc + kpZ * (zref - h);
        const double ev = vzTarget - vz;
        ivz = std::clamp(ivz + ev * dt, -iVzMax, iVzMax);
        const double az = std::clamp(kpVz * ev + kiVz * ivz, -maxAcc, maxAcc);
        const double tilt = std::max(0.5, std::cos(roll) * std::cos(pitch));
        const double thrust = mass * (gravity + az) / tilt;
        // mixer: [T, tx, ty, tz] -> rotor forces, keep torques when saturating
        const double wrench[4]{thrust, tau[0], tau[1], tau[2]};
        std::array<double, 4> f{};
        for (int i = 0; i < 4; ++i) {
          f[i] = 0; for (int j = 0; j < 4; ++j) f[i] += ainv[i][j] * wrench[j];
        }
        const double fMax = k * maxOmega * maxOmega, fMin = k * idleOmega * idleOmega;
        const double hi = *std::max_element(f.begin(), f.end());
        if (hi > fMax) for (auto &x : f) x -= hi - fMax;
        const double lo = *std::min_element(f.begin(), f.end());
        if (lo < fMin) for (auto &x : f) x += fMin - lo;
        for (int i = 0; i < 4; ++i)
          omega[i] = std::sqrt(std::clamp(f[i], fMin, fMax) / k);
      }
    } else {
      phase = 0;
    }
    if (armed || everArmed) SetMotors(_ecm, omega);   // never touch motors before the first arm

    if (lastPublish < 0 || now - lastPublish >= 0.02) {
      gz::msgs::Double_V msg;
      for (double value : {now, double(armed), double(phase), roll, pitch, yaw,
                           rate[0], rate[1], rate[2], h, vz,
                           cmd[0], cmd[1], cmd[2], cmd[3], zref,
                           omega[0], omega[1], omega[2], omega[3]})
        msg.add_data(value);
      statePub.Publish(msg);
      lastPublish = now;
    }
  }
};
}
GZ_ADD_PLUGIN(car_drone::FlightController, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
