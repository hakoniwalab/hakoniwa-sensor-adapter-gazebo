// Rays into a Gazebo world that the host hands over (RayCastPhysics::kGazebo).
//
// Gazebo's physics system casts the rays it finds on a link (RaycastData) in every update, against the
// collision shapes; nothing is rendered. A cast writes the rays, runs one paused update of the host's
// server (the time stands still, nothing moves) and reads the results.
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Physics.hh>
#include <gz/sim/components/PhysicsEnginePlugin.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/RaycastData.hh>
#include <gz/sim/config.hh>

#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"

namespace hakoniwa::sensor_adapter::gazebo {
namespace {

namespace components = gz::sim::components;

// Gives the rays to the physics system before an update and takes the results after it.
class RaySystem final : public gz::sim::System, public gz::sim::ISystemPreUpdate, public gz::sim::ISystemPostUpdate {
public:
    void PreUpdate(const gz::sim::UpdateInfo&, gz::sim::EntityComponentManager& ecm) override
    {
        // The physics system casts every ray it finds in every update: they stay for one.
        if (cast_link_ != gz::sim::kNullEntity) {
            ecm.SetComponentData<components::RaycastData>(cast_link_, components::RaycastDataInfo());
            cast_link_ = gz::sim::kNullEntity;
        }
        if (rays_.rays.empty()) {
            return;
        }
        if (ecm.Component<components::RaycastData>(link_) == nullptr) {
            ecm.CreateComponent(link_, components::RaycastData());
        }
        ecm.SetComponentData<components::RaycastData>(link_, rays_);
#ifdef HAKO_GZ_SIM_NEEDS_RAYCAST
        // a newer gz-sim casts only where it is asked to, once
        if (ecm.Component<components::NeedsRaycast>(link_) == nullptr) {
            ecm.CreateComponent(link_, components::NeedsRaycast(true));
        }
        ecm.SetComponentData<components::NeedsRaycast>(link_, true);
#endif
        cast_link_ = link_;
        rays_.rays.clear();
    }

    void PostUpdate(const gz::sim::UpdateInfo&, const gz::sim::EntityComponentManager& ecm) override
    {
        if (cast_link_ == gz::sim::kNullEntity) {
            return;
        }
        const auto* data = ecm.Component<components::RaycastData>(cast_link_);
        results_ = data == nullptr ? std::vector<components::RaycastResultInfo>() : data->Data().results;
    }

    // The rays of the next update, in the frame of the link.
    void cast_next(gz::sim::Entity link, std::vector<components::RayInfo> rays)
    {
        link_ = link;
        rays_.rays = std::move(rays);
        results_.clear();
    }
    const std::vector<components::RaycastResultInfo>& results() const { return results_; }

private:
    components::RaycastDataInfo rays_{};
    gz::sim::Entity link_{gz::sim::kNullEntity};
    gz::sim::Entity cast_link_{gz::sim::kNullEntity};  // that has the rays of the last update
    std::vector<components::RaycastResultInfo> results_;
};

struct World {
    gz::sim::Server* server{nullptr};
    gz::sim::EntityComponentManager* ecm{nullptr};
    std::shared_ptr<RaySystem> system;
};

class GzRayCaster final : public IRayCaster {
public:
    GzRayCaster(std::shared_ptr<World> world, gz::sim::Entity link, const RayCasterMount& mount)
        : world_(std::move(world)), link_(link), position_(mount.position_m[0], mount.position_m[1], mount.position_m[2]),
          to_link_(mount.orientation_wxyz[0], mount.orientation_wxyz[1], mount.orientation_wxyz[2], mount.orientation_wxyz[3])
    {
    }

    bool cast(const Ray* rays, std::size_t count, double max_distance, RayHit* hits, std::string& error) override
    {
        std::vector<components::RayInfo> in_link(count);
        for (std::size_t i = 0; i < count; ++i) {
            const auto origin = position_ + to_link_.RotateVector({rays[i].origin.x, rays[i].origin.y, rays[i].origin.z});
            const auto direction =
                to_link_.RotateVector({rays[i].direction.x, rays[i].direction.y, rays[i].direction.z});
            in_link[i] = {origin, origin + direction * max_distance};
        }
        world_->system->cast_next(link_, std::move(in_link));
        if (!world_->server->RunOnce(true)) {
            error = "the paused update of the Gazebo server failed";
            return false;
        }
        const auto& results = world_->system->results();
        if (results.size() != count) {
            error = "Gazebo's physics system gave no result for the rays";
            return false;
        }
        for (std::size_t i = 0; i < count; ++i) {
            hits[i] = RayHit{};
            if (std::isfinite(results[i].fraction) && results[i].fraction < 1.0) {
                const auto normal = to_link_.RotateVectorReverse(results[i].normal);
                hits[i].hit = true;
                hits[i].distance = max_distance * results[i].fraction;
                hits[i].normal = {normal.X(), normal.Y(), normal.Z()};
            }
        }
        return true;
    }

private:
    std::shared_ptr<World> world_;
    gz::sim::Entity link_;
    gz::math::Vector3d position_;
    gz::math::Quaterniond to_link_;  // from the sensor's axes
};

class GzRayCastWorld final : public IRayCastWorld {
public:
    explicit GzRayCastWorld(std::shared_ptr<World> world) : world_(std::move(world)) {}

    bool begin_step(std::string&) override { return true; }

    std::unique_ptr<IRayCaster> create_caster(const RayCasterMount& mount, std::string& error) override
    {
        const auto separator = mount.body.find("::");
        if (separator == std::string::npos) {
            error = "a body of a Gazebo world is named <model>::<link>, not " + mount.body;
            return nullptr;
        }
        auto& ecm = *world_->ecm;
        const auto model = ecm.EntityByComponents(components::Model(), components::Name(mount.body.substr(0, separator)));
        const auto link = model == gz::sim::kNullEntity
                              ? gz::sim::kNullEntity
                              : gz::sim::Model(model).LinkByName(ecm, mount.body.substr(separator + 2));
        if (link == gz::sim::kNullEntity) {
            error = "the Gazebo world has no link " + mount.body;
            return nullptr;
        }
        return std::make_unique<GzRayCaster>(world_, link, mount);
    }

private:
    std::shared_ptr<World> world_;
};

// An engine that casts no rays reports no hit for every ray, as an empty world does. What is known: of
// dartsim's collision detectors, the default engine's, only bullet casts rays.
bool casts_rays(const gz::sim::EntityComponentManager& ecm, std::string& error)
{
    const auto world = ecm.EntityByComponents(components::World());
    const auto* engine = ecm.Component<components::PhysicsEnginePlugin>(world);
    if (engine != nullptr && engine->Data().find("dartsim") == std::string::npos) {
        return true;  // another engine: not known
    }
    const auto* detector = ecm.Component<components::PhysicsCollisionDetector>(world);
    if (detector == nullptr || detector->Data() != "bullet") {
        error = "the Gazebo world casts no rays: with dartsim it needs the collision detector bullet "
                "(<physics><dart><collision_detector>bullet</collision_detector></dart></physics>), it has " +
                (detector == nullptr ? std::string("the default one") : detector->Data());
        return false;
    }
    return true;
}

std::unique_ptr<IRayCastWorld> create_ray_cast_world(const RayCastWorldSetup& setup, std::string& error)
{
    if (setup.physics != RayCastPhysics::kGazebo) {
        error = "the gazebo implementation casts rays into a Gazebo world only";
        return nullptr;
    }
    if (setup.physics_version != GZ_SIM_MAJOR_VERSION) {
        error = "the host has gz-sim " + std::to_string(setup.physics_version) + ", this library was built for gz-sim " +
                std::to_string(GZ_SIM_MAJOR_VERSION);
        return nullptr;
    }
    if (setup.model == nullptr || setup.data == nullptr) {
        error = "the host gave no Gazebo server or no entity component manager";
        return nullptr;
    }
    auto world = std::make_shared<World>();
    // The hand-over is untyped and const for every engine; this one runs paused updates of the server.
    world->server = const_cast<gz::sim::Server*>(static_cast<const gz::sim::Server*>(setup.model));
    world->ecm = const_cast<gz::sim::EntityComponentManager*>(
        static_cast<const gz::sim::EntityComponentManager*>(setup.data));
    if (!casts_rays(*world->ecm, error)) {
        return nullptr;
    }
    world->system = std::make_shared<RaySystem>();
    const auto added = world->server->AddSystem(world->system);
    if (!added || !*added) {
        error = "the Gazebo server did not take the ray system";
        return nullptr;
    }
    return std::make_unique<GzRayCastWorld>(std::move(world));
}

}  // namespace
}  // namespace hakoniwa::sensor_adapter::gazebo

HAKO_RAY_CASTER_PROVIDER_DEFINE(gazebo)
{
    static const hakoniwa::sensor_adapter::RayCasterProvider provider = [] {
        hakoniwa::sensor_adapter::RayCasterProvider value;
        value.name = "gazebo";
        value.create_world = &hakoniwa::sensor_adapter::gazebo::create_ray_cast_world;
        return value;
    }();
    return &provider;
}
