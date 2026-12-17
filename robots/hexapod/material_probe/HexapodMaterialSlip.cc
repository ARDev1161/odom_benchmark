// Adapted from robots/go2/material_probe (odom_benchmark #117).
// Evaluation-only: logs Gazebo physics state after a step; optionally sends evaluator records over UDP loopback.
#include "SupportUdp.hh"
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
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
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <sdf/Element.hh>

namespace m11
{
using namespace gz::sim;
class HexapodMaterialSlip : public System, public ISystemConfigure, public ISystemPreUpdate,
                        public ISystemPostUpdate
{
  struct Foot
  {
    const char *label;
    std::string linkName, collisionName;
    Entity link{kNullEntity}, collision{kNullEntity};
  };
  std::array<Foot, 6> feet{{{"leg_l1", {}, {}}, {"leg_l2", {}, {}},
                            {"leg_l3", {}, {}}, {"leg_r1", {}, {}},
                            {"leg_r2", {}, {}}, {"leg_r3", {}, {}}}};
  Entity model{kNullEntity}, floor{kNullEntity};
  std::array<Entity, 4> terrainFloors{kNullEntity, kNullEntity, kNullEntity, kNullEntity};
  bool terrain{false};
  bool planarTerrain{false};
  bool FloorReady() const {
    if (floor == kNullEntity) return false;
    if (terrain) for (const auto e : terrainFloors) if (e == kNullEntity) return false;
    return true;
  }
  bool IsFloor(Entity e) const {
    if (e == floor) return true;
    if (terrain) for (const auto other : terrainFloors) if (e == other) return true;
    return false;
  }
  std::ofstream stream;
  SupportUdp supportUdp;
  std::string scheduleFile;
  bool enablePulse{false};
  bool recordGroundForce{false};
  int64_t pulseStart{0}, pulseEnd{0};
  double forceN{0};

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
    const char *captureForce = std::getenv("M11_HEXAPOD_GROUND_FORCE");
    recordGroundForce = captureForce && std::string(captureForce) == "1";
    const char *terrainMode = std::getenv("M11_HEXAPOD_TERRAIN");
    terrain = terrainMode && std::string(terrainMode) == "1";
    planarTerrain = terrainMode && std::string(terrainMode) == "planar";
    if (recordGroundForce)
      supportUdp.Open(std::getenv("M11_HEXAPOD_SUPPORT_PORT"));
    for (auto &foot : feet)
    {
      foot.linkName = _sdf->Get<std::string>(std::string(foot.label) + "_link");
      foot.collisionName = _sdf->Get<std::string>(std::string(foot.label) + "_collision");
    }
    if (_sdf->HasElement("pulse_schedule"))
    {
      scheduleFile = _sdf->Get<std::string>("pulse_schedule");
      enablePulse = _sdf->Get<bool>("enable_pulse");
    }
    stream.open(_sdf->Get<std::string>("output"));
    stream << std::setprecision(17);
    if (!stream)
      gzerr << "HexapodMaterialSlip could not open its evaluator-only output\n";
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override
  {
    if (!stream)
      return;
    forceN = 0;
    if (!info.paused && !scheduleFile.empty())
    {
      if (!pulseStart)
      {
        std::ifstream schedule(scheduleFile);
        if (!(schedule >> pulseStart >> pulseEnd) || pulseEnd - pulseStart != 100000000)
          pulseStart = pulseEnd = 0;
      }
      const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
      // Force only, applied at each simulated link center of mass. No state reset.
      if (enablePulse && pulseStart > 0 && stamp >= pulseStart && stamp < pulseEnd)
      {
        for (const auto entity : Model(model).Links(ecm))
        {
          const auto *inertial = ecm.Component<components::Inertial>(entity);
          if (!inertial)
            continue;
          const auto mass = inertial->Data().MassMatrix().Mass();
          if (!std::isfinite(mass) || mass <= 0)
            continue;
#ifdef M11_HEXAPOD_LIGHT_CAPTURE
          constexpr double upwardAccel = 6.0;
#else
          constexpr double upwardAccel = 20.0;
#endif
          const gz::math::Vector3d force(0, 0, upwardAccel * mass);
          Link(entity).AddWorldWrench(ecm, force, gz::math::Vector3d::Zero,
                                      inertial->Data().Pose().Pos());
          forceN += force.Z();
        }
      }
    }
    if (!FloorReady())
    {
      const auto world = ecm.ParentEntity(model);
      const auto ground = ecm.EntityByComponents(components::Model(),
          components::Name("ground_plane"), components::ParentEntity(world));
      if (ground != kNullEntity)
      {
        const auto link = Model(ground).LinkByName(ecm, "link");
        if (link != kNullEntity)
        {
          floor = ecm.EntityByComponents(components::Collision(),
              components::Name("collision"), components::ParentEntity(link));
          if (terrain)
          {
            constexpr std::array<const char *,4> names{
                "terrain_west", "terrain_east", "terrain_south", "terrain_north"};
            for (std::size_t i=0; i<names.size(); ++i)
              terrainFloors[i] = ecm.EntityByComponents(components::Collision(),
                  components::Name(names[i]), components::ParentEntity(link));
          }
        }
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
        Link(foot.link).EnableVelocityChecks(ecm);
    }
  }

  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override
  {
    using namespace std::chrono;
    const auto dt = duration_cast<nanoseconds>(info.dt).count();
    if (info.paused || dt <= 0 || !stream)
      return;
    const auto ns = duration_cast<nanoseconds>(info.simTime).count();
    const auto readNs = recordGroundForce ?
        duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count() : 0;
    const bool sendFrame = supportUdp.Active() && ns % 10000000 == 0;
    std::array<char, 6> frame{};
    std::size_t footIndex = 0;
    for (const auto &foot : feet)
    {
      using gz::msgs::Contact;
      const auto *data = ecm.Component<components::ContactSensorData>(foot.collision);
      std::vector<const Contact *> floorPairs;
      unsigned foreignContacts = 0;
      const char *state = "unavailable";
      if (data && FloorReady())
      {
        state = "no_floor_report";
        for (const auto &c : data->Data().contact())
        {
          const auto a = c.collision1().id();
          const auto b = c.collision2().id();
          if ((a == foot.collision && IsFloor(b)) || (b == foot.collision && IsFloor(a)))
            floorPairs.push_back(&c);
          else
            ++foreignContacts;
        }
      }
      if (sendFrame)
        frame[footIndex++] = !data || !FloorReady() ? '?' : floorPairs.empty() ? '0' : '1';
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
      if (!scheduleFile.empty())
      {
        // The unchanged pinned foot collision is a 13 mm sphere at link origin.
        stream << ",\"force_n\":" << forceN << ",\"clearance_m\":";
        if (p && std::isfinite(p->Pos().Z()))
          stream << p->Pos().Z() - 0.013;
        else
          stream << "null";
      }
      if (terrain || planarTerrain)
      {
        if (planarTerrain) stream << ",\"foreign_contacts\":" << foreignContacts;
        stream << ",\"terrain_pos\":";
        if (p) WriteXYZ<MathXYZ>(stream, p->Pos());
        else stream << "[]";
      }
      if (twist && !floorPairs.empty())
      {
        stream << ",\"origin\":";
        WriteXYZ<MathXYZ>(stream, p->Pos());
        stream << ",\"linear\":";
        WriteXYZ<MathXYZ>(stream, *v);
        stream << ",\"angular\":";
        WriteXYZ<MathXYZ>(stream, *w);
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
      stream << "]";
      if (recordGroundForce)
      {
        stream << ",\"read_steady_ns\":" << readNs << ",\"floor_force_world_n\":";
        if (!data || !FloorReady())
          stream << "null";
        else
        {
          stream << '[';
          bool initial = true;
          for (const auto *c : floorPairs)
          {
            for (int i = 0; i < c->position_size(); ++i)
            {
              if (!initial)
                stream << ',';
              initial = false;
              if (c->wrench_size() != c->position_size())
              {
                stream << "null";
                continue;
              }
              const auto &w = c->wrench(i);
              const auto &body = c->collision1().id() == foot.collision ?
                  w.body_1_wrench() : w.body_2_wrench();
              if (body.has_force())
                WriteXYZ<MsgXYZ>(stream, body.force());
              else
                stream << "null";
            }
          }
          stream << ']';
        }
      }
      stream << "}\n";
    }
    if (sendFrame)
      supportUdp.Send(ns, frame);
    stream.flush();
  }
};
}  // namespace m11

GZ_ADD_PLUGIN(m11::HexapodMaterialSlip, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
              gz::sim::ISystemPostUpdate)
