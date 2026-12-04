// Pessoas animadas do Gazebo (actors, walk.dae) nao tem colisao que um lidar do tipo "ray" enxergue.
// Este plugin de mundo move, a cada passo da fisica, o modelo <actor>_corpo (pernas + tronco so com colisao,
// "collide_without_contact": o lidar ve, mas nao empurra nada) para a pose do actor no chao.
// Gerado no mundo por scripts/gen_people.py.
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>

#include <utility>
#include <vector>

namespace gazebo
{
class PeopleBodies : public WorldPlugin
{
public:
  void Load(physics::WorldPtr world, sdf::ElementPtr) override
  {
    world_ = world;
    conn_ = event::Events::ConnectWorldUpdateBegin(std::bind(&PeopleBodies::OnUpdate, this));
  }

private:
  void OnUpdate()
  {
    if (pairs_.empty()) {
      for (const auto & m : world_->Models()) {
        auto actor = boost::dynamic_pointer_cast<physics::Actor>(m);
        if (!actor) {continue;}
        auto body = world_->ModelByName(actor->GetName() + "_corpo");
        if (body) {pairs_.emplace_back(actor, body);}
      }
      if (pairs_.empty()) {return;}
      gzmsg << "[people_bodies] " << pairs_.size() << " pessoas com corpo para os lidars" << std::endl;
    }
    for (auto & p : pairs_) {
      const auto a = p.first->WorldPose();
      p.second->SetWorldPose(ignition::math::Pose3d(a.Pos().X(), a.Pos().Y(), 0, 0, 0, a.Rot().Yaw()));
    }
  }

  physics::WorldPtr world_;
  event::ConnectionPtr conn_;
  std::vector<std::pair<physics::ActorPtr, physics::ModelPtr>> pairs_;
};
GZ_REGISTER_WORLD_PLUGIN(PeopleBodies)
}  // namespace gazebo
