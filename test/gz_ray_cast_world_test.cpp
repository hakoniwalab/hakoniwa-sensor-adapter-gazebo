// Tests of the rays into a Gazebo world that a host hands over (RCP-300..340 of hakoniwa-sensor-adapter),
// and of the LiDAR with them. The host here is a gz-sim server with a wall and a vehicle that does not fall.
#include "hakoniwa/sensor_adapter/gazebo/gz_lidar_sensor_adapter.hpp"
#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <unistd.h>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/config.hh>

HAKO_RAY_CASTER_PROVIDER_DECLARE(gazebo);

namespace sa = hakoniwa::sensor_adapter;

namespace {

int failures = 0;

void check(bool condition, const std::string& what)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", what.c_str());
        ++failures;
    }
}

// What a host has: the entities of its server, and the count of its own updates.
class HostSystem final : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPostUpdate {
public:
    void Configure(const gz::sim::Entity&, const std::shared_ptr<const sdf::Element>&,
                   gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
    {
        this->ecm = &ecm;
    }
    void PostUpdate(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager&) override
    {
        time = info.simTime;
        ++updates;
    }

    gz::sim::EntityComponentManager* ecm{nullptr};
    std::chrono::steady_clock::duration time{};
    int updates{0};
};

// A wall whose near face is at x = 4.5, and a vehicle at the origin: link "body", and link "turned" 1 m up
// that looks to the west (+y). The vehicle has no shape.
std::string world(bool casts_rays)
{
    return std::string("<?xml version='1.0'?><sdf version='1.9'><world name='rays'>"
                       "<physics name='step' type='ignored'><max_step_size>0.001</max_step_size>"
                       "<real_time_factor>0</real_time_factor>") +
           (casts_rays ? "<dart><collision_detector>bullet</collision_detector></dart>" : "") +
           "</physics><plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>"
           "<model name='wall'><static>true</static><pose>5 0 0 0 0 0</pose><link name='link'>"
           "<collision name='c'><geometry><box><size>1 20 20</size></box></geometry></collision></link></model>"
           "<model name='side'><static>true</static><pose>0 8 0 0 0 0</pose><link name='link'>"
           "<collision name='c'><geometry><box><size>20 1 20</size></box></geometry></collision></link></model>"
           "<model name='vehicle'><static>true</static><link name='body'/>"
           "<link name='turned'><pose>0 0 1 0 0 1.5707963267948966</pose></link></model>"
           "</world></sdf>";
}

struct Host {
    explicit Host(bool casts_rays)
    {
        gz::sim::ServerConfig config;
        config.SetSdfString(world(casts_rays));
        server = std::make_unique<gz::sim::Server>(config);
        system = std::make_shared<HostSystem>();
        const auto added = server->AddSystem(system);
        check(added && *added && system->ecm != nullptr, "the host has a server");
    }

    sa::RayCastWorldSetup setup() const
    {
        sa::RayCastWorldSetup value;
        value.physics = sa::RayCastPhysics::kGazebo;
        value.physics_version = GZ_SIM_MAJOR_VERSION;
        value.model = server.get();
        value.data = system->ecm;
        return value;
    }

    std::unique_ptr<gz::sim::Server> server;
    std::shared_ptr<HostSystem> system;
};

sa::RayCasterMount mount(const std::string& body)
{
    sa::RayCasterMount value;
    value.body = body;
    return value;
}

sa::Ray ray(double x, double y, double z)
{
    const double length = std::sqrt(x * x + y * y + z * z);
    return {{0.0, 0.0, 0.0}, {x / length, y / length, z / length}};
}

void rays_into_the_world(const sa::RayCasterProvider& provider)
{
    Host host(true);
    std::string error;
    auto world = provider.create_world(host.setup(), error);
    check(world != nullptr, "the world is taken: " + error);
    if (!world) return;
    check(host.server->RunOnce(false) && world->begin_step(error), "a step of the host");
    const auto time = host.system->time;

    auto body = world->create_caster(mount("vehicle::body"), error);
    check(body != nullptr, "a caster on vehicle::body: " + error);
    const std::vector<sa::Ray> rays{ray(1, 0, 0), ray(1, 1, 0), ray(-1, 0, 0), ray(0, 1, 0), ray(1, 0, 1)};
    std::vector<sa::RayHit> hits(rays.size());
    check(body && body->cast(rays.data(), rays.size(), 30.0, hits.data(), error), "cast: " + error);
    check(hits[0].hit && std::fabs(hits[0].distance - 4.5) < 1e-3, "ahead: 4.5 m, got " + std::to_string(hits[0].distance));
    check(hits[1].hit && std::fabs(hits[1].distance - 4.5 * std::sqrt(2.0)) < 1e-3, "at 45 degrees: 6.36 m");
    check(!hits[2].hit, "nothing behind");
    check(hits[3].hit && std::fabs(hits[3].distance - 7.5) < 1e-3, "to the west: 7.5 m");
    check(hits[4].hit && std::fabs(hits[4].distance - 4.5 * std::sqrt(2.0)) < 1e-3, "upward at 45 degrees: 6.36 m");
    check(std::fabs(hits[0].normal.x + 1.0) < 1e-6 && hits[0].object_id == -1, "the normal looks at the sensor, no object id");
    check(host.system->time == time, "the time stands still during a cast");

    check(body && body->cast(rays.data(), rays.size(), 4.0, hits.data(), error) && !hits[0].hit,
          "a wall beyond the maximum distance is no hit");

    // a mount 0.5 m ahead of a link that looks to the west, the sensor turned back to the north
    auto turned_mount = mount("vehicle::turned");
    turned_mount.position_m = {0.5, 0.0, 0.0};
    const double half = -0.5 * 1.5707963267948966;
    turned_mount.orientation_wxyz = {std::cos(half), 0.0, 0.0, std::sin(half)};
    auto turned = world->create_caster(turned_mount, error);
    check(turned && turned->cast(rays.data(), 1, 30.0, hits.data(), error), "a turned link: " + error);
    check(hits[0].hit && std::fabs(hits[0].distance - 4.5) < 1e-3, "the mount turns the rays: " + std::to_string(hits[0].distance));
    auto west = world->create_caster(mount("vehicle::turned"), error);
    check(west && west->cast(rays.data(), 1, 30.0, hits.data(), error) && std::fabs(hits[0].distance - 7.5) < 1e-3,
          "the link turns the rays");

    std::string why;
    check(world->create_caster(mount("body"), why) == nullptr && why.find("<model>::<link>") != std::string::npos,
          "a body without its model is refused");
    check(world->create_caster(mount("vehicle::wing"), why) == nullptr && why.find("vehicle::wing") != std::string::npos,
          "an unknown link is refused");

    // The LiDAR of this repository with these rays: 5 rays from -60 to 60 degrees, 1 to 10 m
    const std::string path = std::string(HAKO_GZ_TEST_BINARY_DIR) + "/ray-world-lidar.sdf";
    if (FILE* file = std::fopen(path.c_str(), "w")) {
        std::fputs("<sdf version='1.11'><model name='m'><link name='l'><sensor name='s' type='lidar'><update_rate>100</update_rate>"
                   "<lidar><scan><horizontal><samples>5</samples><min_angle>-1.0471975511966</min_angle>"
                   "<max_angle>1.0471975511966</max_angle></horizontal></scan><range><min>1</min><max>10</max></range>"
                   "</lidar></sensor></link></model></sdf>", file);
        std::fclose(file);
    }
    sa::LidarAdapterSetup setup;
    setup.config_path = path;
    setup.physics_step_ns = 1000000;
    setup.ray_caster = body.get();
    auto lidar = sa::gazebo::create_gz_lidar_sensor_adapter(setup, error);
    check(lidar != nullptr, "the LiDAR: " + error);
    sa::LidarScan scan;
    sa::SensorPoseTruth truth;
    check(lidar && lidar->step(truth, scan, error) && scan.updated, "a scan: " + error);
    if (lidar) {
        // the last ray meets the wall in the west first
        const double expected[5] = {9.0, 4.5 / std::cos(0.5235987755983), 4.5, 4.5 / std::cos(0.5235987755983),
                                    7.5 / std::sin(1.0471975511966)};
        for (int i = 0; i < 5; ++i) {
            check(std::fabs(scan.ranges[i] - expected[i]) < 1e-3,
                  "LiDAR ray " + std::to_string(i) + ": " + std::to_string(scan.ranges[i]));
        }
    }
}

void refusals(const sa::RayCasterProvider& provider)
{
    Host host(true);
    std::string why;
    auto setup = host.setup();
    setup.physics = sa::RayCastPhysics::kMujoco;
    check(provider.create_world(setup, why) == nullptr && !why.empty(), "another engine is refused");
    setup = host.setup();
    setup.physics_version += 1;
    check(provider.create_world(setup, why) == nullptr && why.find("gz-sim") != std::string::npos,
          "another gz-sim version is refused");
    setup = host.setup();
    setup.data = nullptr;
    check(provider.create_world(setup, why) == nullptr && !why.empty(), "a world without entities is refused");

    // RCP-340: a world whose collision detector casts no rays
    Host plain(false);
    check(provider.create_world(plain.setup(), why) == nullptr && why.find("collision detector bullet") != std::string::npos,
          "a world that casts no rays is refused with the reason (got: " + why + ")");
}

}  // namespace

int main()
{
    // gz-sim opens a transport node: keep it on this host and apart from other programs
    setenv("GZ_IP", "127.0.0.1", 0);
    setenv("GZ_PARTITION", ("hako_gz_rays_" + std::to_string(static_cast<long>(getpid()))).c_str(), 1);
    const sa::RayCasterProvider* provider = HAKO_RAY_CASTER_PROVIDER_ENTRY(gazebo)();
    check(provider != nullptr && provider->version == sa::kRayCasterProviderVersion &&
              std::string(provider->name) == "gazebo" && provider->create_world != nullptr,
          "the descriptor");
    if (provider != nullptr) {
        rays_into_the_world(*provider);
        refusals(*provider);
    }
    if (failures != 0) {
        std::fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    std::printf("gz_ray_cast_world_test: OK\n");
    return 0;
}
