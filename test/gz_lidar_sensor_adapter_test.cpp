// Tests of the gz-sensors LiDAR adapter through the interface, with a made-up world in the
// sensor's axes: a wall at x = wall, and nothing else.
#include "hakoniwa/sensor_adapter/gazebo/gz_lidar_sensor_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

namespace sa = hakoniwa::sensor_adapter;

namespace {

int failures = 0;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

void check(bool condition, const std::string& what)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", what.c_str());
        ++failures;
    }
}

class Wall : public sa::IRayCaster {
public:
    bool cast(const sa::Ray* rays, std::size_t count, double max_distance, sa::RayHit* hits, std::string& error) override
    {
        ++casts;
        if (fails) {
            error = "host failure";
            return false;
        }
        for (std::size_t i = 0; i < count; ++i) {
            const auto& r = rays[i];
            const double length = std::hypot(r.direction.x, r.direction.y, r.direction.z);
            check(std::fabs(length - 1.0) < 1e-12, "the direction of a ray has the length 1");
            const double distance = r.direction.x > 1e-9 ? (x - r.origin.x) / r.direction.x : -1.0;
            hits[i] = sa::RayHit{};
            if (distance >= 0.0 && distance <= max_distance) {
                hits[i].hit = true;
                hits[i].distance = distance;
                hits[i].object_id = 7;
            }
        }
        return true;
    }

    double x{4.0};
    int casts{0};
    bool fails{false};
};

sa::SensorPoseTruth pose(int k)
{
    sa::SensorPoseTruth truth;
    truth.sim_time_ns = static_cast<std::uint64_t>(k) * 1000000;
    truth.position_world = {0.5 * k, 0.0, 0.0};
    return truth;
}

std::string write_file(const std::string& name, const std::string& text)
{
    const std::string path = std::string(HAKO_GZ_TEST_BINARY_DIR) + "/" + name;
    std::ofstream(path) << text;
    return path;
}

// A small LiDAR: 3 rows of 5 rays, 30 degrees apart, 1 to 10 m, 100 Hz
std::string definition(const std::string& extra, const std::string& type = "lidar", const std::string& range = "1 10",
                       const std::string& pose = "")
{
    const std::string min = range.substr(0, range.find(' '));
    const std::string max = range.substr(range.find(' ') + 1);
    return "<sdf version='1.11'><model name='m'><link name='l'><sensor name='s' type='" + type + "'>" + pose +
           "<update_rate>100</update_rate><lidar><scan>"
           "<horizontal><samples>5</samples><min_angle>-1.0471975511966</min_angle><max_angle>1.0471975511966</max_angle></horizontal>"
           "<vertical><samples>3</samples><min_angle>-0.5235987755983</min_angle><max_angle>0.5235987755983</max_angle></vertical>"
           "</scan><range><min>" + min + "</min><max>" + max + "</max></range>" + extra +
           "</lidar></sensor></link></model></sdf>";
}

std::unique_ptr<sa::ILidarSensorAdapter> make(const std::string& path, sa::IRayCaster* caster, std::string& error)
{
    sa::LidarAdapterSetup setup;
    setup.config_path = path;
    setup.physics_step_ns = 1000000;
    setup.has_random_seed = true;
    setup.random_seed = 9201;
    setup.ray_caster = caster;
    return sa::gazebo::create_gz_lidar_sensor_adapter(setup, error);
}

double angle(int i) { return (-60.0 + 30.0 * i) * 3.14159265358979323846 / 180.0; }
double elevation(int row) { return (-30.0 + 30.0 * row) * 3.14159265358979323846 / 180.0; }

void truth_without_noise()
{
    std::string error;
    Wall wall;
    auto lidar = make(write_file("lidar-small.sdf", definition("")), &wall, error);
    check(lidar != nullptr, "created: " + error);
    if (!lidar) return;
    sa::LidarScan out;
    for (int k = 0; k < 25; ++k) {
        wall.x = 4.0 + 0.01 * k;
        check(lidar->step(pose(k), out, error), "step: " + error);
        const int measured = k - k % 10;
        check(out.updated == (k % 10 == 0), "a scan every 10 steps");
        check(out.sample_time_ns == pose(measured).sim_time_ns && out.pose_at_end.position_world.x == 0.5 * measured,
              "the time and the pose are those of the measurement");
        check(out.horizontal_count == 5 && out.vertical_count == 3 && out.point_count > 0, "3 rows of 5");
        const double x = 4.0 + 0.01 * measured;
        std::uint32_t point = 0;
        for (int row = 0; row < 3; ++row) {
            for (int i = 0; i < 5; ++i) {
                const double along = std::cos(elevation(row)) * std::cos(angle(i));
                const double expected = x / along <= 10.0 ? x / along : kInfinity;
                const double range = out.ranges[row * 5 + i];
                check(expected == kInfinity ? range == kInfinity : std::fabs(range - expected) < 1e-5,
                      "row " + std::to_string(row) + " ray " + std::to_string(i) + ": " + std::to_string(range));
                if (expected == kInfinity) continue;
                const auto& p = out.points[point++];
                check(p.ring == row && p.object_id == 7 && std::fabs(p.x - x) < 1e-5 &&
                          std::fabs(p.y - expected * std::cos(elevation(row)) * std::sin(angle(i))) < 1e-5 &&
                          std::fabs(p.z - expected * std::sin(elevation(row))) < 1e-5,
                      "the point lies on the wall");
            }
        }
        check(point == out.point_count, "a point for every finite range");
    }
    check(wall.casts == 3, "rays only when a scan is due");
    check(std::fabs(out.angle_increment - angle(1) + angle(0)) < 1e-9 &&
              std::fabs(out.vertical_angle_min - elevation(0)) < 1e-9 && out.range_min == 1.0 && out.range_max == 10.0,
          "the angles and the range are told");
    check(out.scan_time == 0.0 && out.time_increment == 0.0, "the whole scan is of one moment");
}

// As in Gazebo: the rays start at the shortest range.
void nearer_than_the_minimum()
{
    std::string error;
    Wall wall;
    wall.x = 0.4;
    auto lidar = make(write_file("lidar-near.sdf", definition("")), &wall, error);
    sa::LidarScan out;
    check(lidar && lidar->step(pose(0), out, error), "near: " + error);
    if (!lidar) return;
    check(out.ranges[7] == static_cast<float>(kInfinity), "an object nearer than the minimum is not seen");
}

void noise()
{
    std::string error;
    Wall wall;
    const std::string gaussian = "<noise><type>gaussian</type><mean>0</mean><stddev>0.05</stddev></noise>";
    const std::string path = write_file("lidar-noise.sdf", definition(gaussian));
    const auto run = [&] {
        std::vector<double> errors;
        auto lidar = make(path, &wall, error);
        check(lidar != nullptr, "noise: " + error);
        sa::LidarScan out;
        for (int k = 0; lidar && k < 20000; ++k) {
            check(lidar->step(pose(k), out, error), error);
            if (out.updated) errors.push_back(out.ranges[7] - wall.x);
        }
        return errors;
    };
    const auto errors = run();
    double sum = 0.0, square = 0.0;
    for (const double e : errors) {
        sum += e;
        square += e * e;
    }
    const double mean = sum / errors.size();
    const double deviation = std::sqrt(square / errors.size() - mean * mean);
    check(errors.size() == 2000 && std::fabs(mean) < 0.005 && std::fabs(deviation - 0.05) < 0.004,
          "the noise is that of the definition: " + std::to_string(mean) + " " + std::to_string(deviation));
    check(run() == errors, "the same seed gives the same noise");

    wall.x = 9.999;
    auto lidar = make(path, &wall, error);
    sa::LidarScan out;
    bool clipped = false;
    for (int k = 0; lidar && k < 500; ++k) {
        check(lidar->step(pose(k), out, error), error);
        check(out.ranges[7] <= 10.0F, "no range beyond the maximum");
        clipped = clipped || (out.ranges[7] == 10.0F && (out.flags & sa::kSensorFlagSaturated) != 0);
    }
    check(clipped, "a clipped range is flagged");
    wall.x = 4.0;
}

void period_and_errors()
{
    std::string error;
    Wall wall;
    auto lidar = make(write_file("lidar-errors.sdf", definition("")), &wall, error);
    sa::LidarScan out;
    check(lidar && lidar->step(pose(0), out, error), error);
    if (!lidar) return;
    check(!lidar->step(pose(2), out, error), "a skipped time is an error");
    std::uint64_t period = 0;
    check(lidar->update_period_ns(period) && period == 10000000, "the period of the definition");
    check(!lidar->set_update_period_ns(1500000, error) && lidar->set_update_period_ns(2000000, error), "a new period");
    check(lidar->step(pose(1), out, error) && !out.updated, "step 1");
    wall.fails = true;
    check(!lidar->step(pose(2), out, error) && error == "host failure", "a failure of the rays is told");
    wall.fails = false;
    check(lidar->step(pose(2), out, error) && out.updated, "and the step may be repeated");
    check(lidar->reset(error) && lidar->update_period_ns(period) && period == 10000000 &&
              lidar->step(pose(0), out, error) && out.updated,
          "a reset starts again: " + error);

    const auto refused = [&](const std::string& name, const std::string& text, const std::string& word) {
        std::string why;
        check(make(write_file(name, text), &wall, why) == nullptr && why.find(word) != std::string::npos,
              name + " is refused (got: " + why + ")");
    };
    refused("lidar-gpu.sdf", definition("", "gpu_lidar"), "type=\"lidar\"");
    refused("lidar-pose.sdf", definition("", "lidar", "1 10", "<pose>0 0 1 0 0 0</pose>"), "<pose>");
    refused("lidar-quantized.sdf", definition("<noise><type>gaussian_quantized</type><stddev>0.1</stddev></noise>"), "<noise>");
    refused("lidar-range.sdf", definition("", "lidar", "5 5"), "<range>");
    std::string why;
    check(make(std::string(HAKO_GZ_TEST_CONFIG_DIR) + "/lidar-ideal.sdf", nullptr, why) == nullptr &&
              why.find("ray caster") != std::string::npos,
          "no ray caster is refused");
    const auto caps = lidar->capabilities();
    check(caps.requires_ray_caster && caps.noise && !caps.resolution && !caps.rotating_scan && !caps.range_dependent_accuracy && !caps.intensity,
          "the capabilities");
}

}  // namespace

int main()
{
    truth_without_noise();
    nearer_than_the_minimum();
    noise();
    period_and_errors();
    if (failures != 0) {
        std::fprintf(stderr, "%d failure(s)\n", failures);
        return 1;
    }
    std::printf("gz_lidar_sensor_adapter_test: OK\n");
    return 0;
}
