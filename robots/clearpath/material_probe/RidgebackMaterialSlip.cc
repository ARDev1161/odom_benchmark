// Adapted from robots/hexapod/material_probe (odom_benchmark #122).
// Evaluation-only: logs Gazebo physics state after a step; publishes no transport topics.
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <optional>
#include <iomanip>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <sdf/Element.hh>

namespace m11
{
using namespace gz::sim;
class RidgebackMaterialSlip : public System, public ISystemConfigure, public ISystemPreUpdate,
                        public ISystemPostUpdate
{
  struct Foot
  {
    const char *label;
    std::string linkName, collisionName;
    Entity link{kNullEntity}, collision{kNullEntity};
  };
  std::array<Foot, 4> feet{{{"front_left", {}, {}}, {"front_right", {}, {}},
                            {"rear_left", {}, {}}, {"rear_right", {}, {}}}};
  Entity model{kNullEntity}, floor{kNullEntity};
  std::ofstream stream;

  template <class Components, class Vector>
  static void WriteXYZ(std::ostream &out, const Vector &v)
  {
    const auto xyz = Components::Get(v);
    if (std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2]))
      out << '[' << xyz[0] << ',' << xyz[1] << ',' << xyz[2] << ']';
    else
      out << "[]";
  }
  struct MathXYZ
  {
    static std::array<double, 3> Get(const gz::math::Vector3d &v)
    { return {v.X(), v.Y(), v.Z()}; }
  };
  struct MsgXYZ
  {
    static std::array<double, 3> Get(const gz::msgs::Vector3d &v)
    { return {v.x(), v.y(), v.z()}; }
  };

public:
  void Configure(const Entity &_model, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &, EventManager &) override
  {
    model = _model;
    for (auto &foot : feet)
    {
      foot.linkName = _sdf->Get<std::string>(std::string(foot.label) + "_link");
      foot.collisionName = _sdf->Get<std::string>(std::string(foot.label) + "_collision");
    }
    stream.open(_sdf->Get<std::string>("output"));
    stream << std::setprecision(17);
    if (!stream)
      gzerr << "RidgebackMaterialSlip could not open its evaluator-only output\n";
  }

  void PreUpdate(const UpdateInfo &, EntityComponentManager &ecm) override
  {
    if (!stream)
      return;
    if (floor == kNullEntity)
    {
      const auto world = ecm.ParentEntity(model);
      const auto ground = ecm.EntityByComponents(components::Model(),
          components::Name("floor"), components::ParentEntity(world));
      if (ground != kNullEntity)
      {
        const auto link = Model(ground).LinkByName(ecm, "link");
        if (link != kNullEntity)
          floor = ecm.EntityByComponents(components::Collision(),
              components::Name("collision"), components::ParentEntity(link));
      }
    }
    for (auto &foot : feet)
    {
      if (foot.collision != kNullEntity)
        continue;
      foot.link = Model(model).LinkByName(ecm, foot.linkName);
      if (foot.link == kNullEntity)
        continue;
      foot.collision = ecm.EntityByComponents(components::Collision(),
          components::Name(foot.collisionName), components::ParentEntity(foot.link));
      if (foot.collision != kNullEntity)
      {
        Link(foot.link).EnableVelocityChecks(ecm);
        // Harmonic Physics::UpdateCollisions updates this native component
        // when requested on a collision; no publishing Contact system needed.
        if (!ecm.Component<components::ContactSensorData>(foot.collision))
          ecm.CreateComponent(foot.collision, components::ContactSensorData());
      }
    }
  }

  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override
  {
    using namespace std::chrono;
    const auto dt = duration_cast<nanoseconds>(info.dt).count();
    if (info.paused || dt <= 0 || !stream)
      return;
    const auto ns = duration_cast<nanoseconds>(info.simTime).count();
    const auto bodyEntity = Model(model).LinkByName(ecm, "base_link");
    const auto body = bodyEntity == kNullEntity ? std::nullopt : Link(bodyEntity).WorldPose(ecm);
    for (const auto &foot : feet)
    {
      using gz::msgs::Contact;
      const auto *data = ecm.Component<components::ContactSensorData>(foot.collision);
      std::vector<const Contact *> floorPairs;
      const char *state = "unavailable";
      if (data && floor != kNullEntity)
      {
        state = "no_floor_report";
        for (const auto &c : data->Data().contact())
        {
          const auto a = c.collision1().id();
          const auto b = c.collision2().id();
          if ((a == foot.collision && b == floor) || (b == foot.collision && a == floor))
            floorPairs.push_back(&c);
        }
      }
      const Link link(foot.link);
      const auto p = foot.link == kNullEntity ? std::nullopt : link.WorldPose(ecm);
      const auto v = link.WorldLinearVelocity(ecm);
      const auto w = link.WorldAngularVelocity(ecm);
      const bool twist = p && v && w;
      if (!floorPairs.empty())
        state = twist ? "contact" : "contact_no_twist";
      stream << "{\"tick\":" << info.iterations << ",\"stamp_ns\":" << ns
             << ",\"dt_ns\":" << dt << ",\"leg\":\"" << foot.label
             << "\",\"state\":\"" << state << "\"";
      if (twist && !floorPairs.empty())
      {
        stream << ",\"origin\":";
        WriteXYZ<MathXYZ>(stream, p->Pos());
        stream << ",\"linear\":";
        WriteXYZ<MathXYZ>(stream, *v);
        stream << ",\"angular\":";
        WriteXYZ<MathXYZ>(stream, *w);
        const std::string label(foot.label);
        const double side = label == "front_left" || label == "rear_right" ? -1.0 : 1.0;
        stream << ",\"drive\":";
        if (body)
          WriteXYZ<MathXYZ>(stream, body->Rot().RotateVector(gz::math::Vector3d(1., side, 0.)));
        else
          stream << "[]";
      }
      stream << ",\"points\":[";
      bool first = true;
      for (const auto *c : floorPairs)
      {
        for (int i = 0; i < c->position_size(); ++i)
        {
          if (!first)
            stream << ',';
          first = false;
          stream << '[';
          WriteXYZ<MsgXYZ>(stream, c->position(i));
          stream << ',';
          if (c->normal_size() == c->position_size())
            WriteXYZ<MsgXYZ>(stream, c->normal(i));
          else
            stream << "[]";
          stream << ']';
        }
      }
      stream << "]}\n";
    }
    stream.flush();
  }
};
}  // namespace m11

GZ_ADD_PLUGIN(m11::RidgebackMaterialSlip, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
              gz::sim::ISystemPostUpdate)
