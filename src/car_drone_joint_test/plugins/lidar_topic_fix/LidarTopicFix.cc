// Restore sensor topic metadata required by Gazebo Harmonic VisualizeLidar.
#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/GpuLidar.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/plugin/Register.hh>
namespace car_drone {
class LidarTopicFix final : public gz::sim::System,
                           public gz::sim::ISystemPreUpdate {
 public: void PreUpdate(const gz::sim::UpdateInfo &,
                        gz::sim::EntityComponentManager &_ecm) override {
   _ecm.Each<gz::sim::components::GpuLidar>(
     [&_ecm](const gz::sim::Entity &_entity,
             const gz::sim::components::GpuLidar *_lidar) {
       const auto &topic = _lidar->Data().Topic();
       if (!topic.empty() &&
           !_ecm.Component<gz::sim::components::SensorTopic>(_entity)) {
         _ecm.CreateComponent(_entity,
           gz::sim::components::SensorTopic(topic));
       }
       return true;
     });
 }
};
}
GZ_ADD_PLUGIN(car_drone::LidarTopicFix, gz::sim::System,
              gz::sim::ISystemPreUpdate)
