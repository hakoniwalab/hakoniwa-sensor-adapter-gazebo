#include "hakoniwa/sensor_adapter/gazebo/gz_lidar_sensor_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <gz/sensors/CpuLidarSensor.hh>
#include <gz/sensors/SensorFactory.hh>
#include <sdf/Lidar.hh>
#include <sdf/Noise.hh>

#include "gz_adapter_common.hpp"

namespace hakoniwa::sensor_adapter::gazebo {
namespace {

/*
 * CpuLidarSensor makes the rays, turns the results of an engine into ranges and adds the noise.
 * The engine is the host's ray caster. As in Gazebo, a ray starts at the shortest range, so an
 * object nearer than that is not seen and does not hide what is behind it.
 *
 * Sensor::Update is not called: it only publishes the scan on a Gazebo topic.
 */
class GzLidarSensorAdapter : public ILidarSensorAdapter {
public:
    explicit GzLidarSensorAdapter(const LidarAdapterSetup& setup) : setup_(setup), clock_(setup.physics_step_ns) {}

    bool initialize(std::string& error)
    {
        if (setup_.physics_step_ns == 0) {
            error = "physics_step_ns must be positive";
            return false;
        }
        if (setup_.ray_caster == nullptr) {
            error = "the LiDAR needs the host's ray caster";
            return false;
        }
        if (!detail::load_sensor_sdf(setup_.config_path, sdf::SensorType::LIDAR, "lidar", sdf_, error) ||
            !check_definition(error)) {
            return false;
        }
        sdf_.SetTopic(detail::unique_topic(setup_));
        detail::seed_random(setup_);
        if (!create_sensor(error) ||
            !detail::period_from_update_rate(sensor_->UpdateRate(), setup_.physics_step_ns, configured_period_ns_,
                                             error)) {
            return false;
        }
        update_period_ns_ = configured_period_ns_;
        make_rays();
        return true;
    }

    // A step that fails does not advance the time: the host may repeat it.
    bool step(const SensorPoseTruth& truth, LidarScan& out, std::string& error) override
    {
        detail::StepClock clock = clock_;
        if (!clock.advance(truth.sim_time_ns, error)) {
            return false;
        }
        if (truth.sim_time_ns % update_period_ns_ == 0) {
            if (!setup_.ray_caster->cast(rays_.data(), rays_.size(), range_max_ - range_min_, hits_.data(), error)) {
                return false;
            }
            measure(truth);
        } else {
            last_.updated = false;
        }
        clock_ = clock;
        out = last_;
        return true;
    }

    bool reset(std::string& error) override
    {
        if (!create_sensor(error)) {
            return false;
        }
        clock_.reset();
        update_period_ns_ = configured_period_ns_;
        points_.clear();
        clear_scan();
        return true;
    }

    bool update_period_ns(std::uint64_t& period_ns) const override
    {
        period_ns = update_period_ns_;
        return true;
    }

    bool set_update_period_ns(std::uint64_t period_ns, std::string& error) override
    {
        if (!detail::validate_update_period(period_ns, setup_.physics_step_ns, error)) {
            return false;
        }
        update_period_ns_ = period_ns;
        error.clear();
        return true;
    }

    LidarAdapterCapabilities capabilities() const override
    {
        LidarAdapterCapabilities caps{};
        caps.requires_ray_caster = true;
        caps.noise = true;
        caps.object_id = true;
        // All rays of a scan are cast at once, and one noise is for every range.
        return caps;
    }

    const std::vector<LogColumn>& log_columns() const override { return columns_; }
    void log_values(std::vector<double>& values) const override { values.clear(); }

private:
    // What gz-sensors would only warn about, or not notice.
    bool check_definition(std::string& error) const
    {
        const sdf::Lidar* lidar = sdf_.LidarSensor();
        if (lidar == nullptr) {
            error = "the sensor has no <lidar>";
            return false;
        }
        const auto noise = lidar->LidarNoise().Type();
        if (noise != sdf::NoiseType::NONE && noise != sdf::NoiseType::GAUSSIAN) {
            error = "the <noise> of the lidar must be of the type \"none\" or \"gaussian\"";
            return false;
        }
        if (!std::isfinite(lidar->RangeMax()) || !(lidar->RangeMin() >= 0.0) || lidar->RangeMin() >= lidar->RangeMax()) {
            error = "the <range> of the lidar must have 0 <= min < max, and max must be finite";
            return false;
        }
        if (lidar->HorizontalScanMaxAngle() < lidar->HorizontalScanMinAngle() ||
            lidar->VerticalScanMaxAngle() < lidar->VerticalScanMinAngle()) {
            error = "a <max_angle> of the lidar is less than its <min_angle>";
            return false;
        }
        return true;
    }

    bool create_sensor(std::string& error)
    {
        gz::sensors::SensorFactory factory;
        auto sensor = factory.CreateSensor<gz::sensors::CpuLidarSensor>(sdf_);
        if (!sensor) {
            error = "gz-sensors could not create the lidar sensor";
            return false;
        }
        sensor_ = std::move(sensor);
        return true;
    }

    void make_rays()
    {
        range_min_ = sensor_->RangeMin();
        range_max_ = sensor_->RangeMax();
        for (const auto& [start, end] : sensor_->GenerateRays()) {
            const auto direction = (end - start).Normalized();
            rays_.push_back({{start.X(), start.Y(), start.Z()}, {direction.X(), direction.Y(), direction.Z()}});
        }
        hits_.resize(rays_.size());
        results_.resize(rays_.size());
        ranges_.assign(rays_.size(), std::numeric_limits<float>::infinity());
        intensities_.assign(rays_.size(), 0.0F);
        points_.reserve(rays_.size());
        clear_scan();
    }

    void clear_scan()
    {
        const auto step = [](double min, double max, unsigned int count) {
            return count > 1 ? (max - min) / (count - 1) : 0.0;
        };
        last_ = {};
        last_.horizontal_count = sensor_->RayCount();
        last_.vertical_count = sensor_->VerticalRayCount();
        last_.angle_min = sensor_->AngleMin().Radian();
        last_.angle_max = sensor_->AngleMax().Radian();
        last_.angle_increment = step(last_.angle_min, last_.angle_max, last_.horizontal_count);
        last_.vertical_angle_min = sensor_->VerticalAngleMin().Radian();
        last_.vertical_angle_max = sensor_->VerticalAngleMax().Radian();
        last_.vertical_angle_increment = step(last_.vertical_angle_min, last_.vertical_angle_max, last_.vertical_count);
        last_.range_min = range_min_;
        last_.range_max = range_max_;
        std::fill(ranges_.begin(), ranges_.end(), std::numeric_limits<float>::infinity());
        last_.ranges = ranges_.data();
        last_.intensities = intensities_.data();
        last_.points = points_.data();
    }

    void measure(const SensorPoseTruth& truth)
    {
        for (std::size_t i = 0; i < hits_.size(); ++i) {
            results_[i].fraction = hits_[i].hit ? hits_[i].distance / (range_max_ - range_min_)
                                                : std::numeric_limits<double>::infinity();
        }
        sensor_->SetRaycastResults(results_);
        sensor_->Ranges(measured_);

        last_.flags = 0;
        points_.clear();
        for (std::size_t i = 0; i < measured_.size(); ++i) {
            const double range = measured_[i];
            ranges_[i] = static_cast<float>(range);
            if (!std::isfinite(range)) {
                continue;
            }
            if (has_noise() && (range == range_min_ || range == range_max_)) {
                last_.flags |= kSensorFlagSaturated;
            }
            const Vector3& direction = rays_[i].direction;
            LidarPoint point{};
            point.x = static_cast<float>(range * direction.x);
            point.y = static_cast<float>(range * direction.y);
            point.z = static_cast<float>(range * direction.z);
            point.ring = static_cast<decltype(point.ring)>(i / last_.horizontal_count);
            point.object_id = hits_[i].object_id;
            points_.push_back(point);
        }
        last_.updated = true;
        last_.sample_time_ns = truth.sim_time_ns;
        last_.pose_at_end = truth;
        last_.points = points_.data();
        last_.point_count = static_cast<std::uint32_t>(points_.size());
    }

    // As CpuLidarSensor decides it: a noise with only zeros is none.
    bool has_noise() const
    {
        const sdf::Noise& noise = sdf_.LidarSensor()->LidarNoise();
        return noise.Type() == sdf::NoiseType::GAUSSIAN &&
               (noise.Mean() != 0.0 || noise.StdDev() != 0.0 || noise.BiasMean() != 0.0 ||
                noise.DynamicBiasStdDev() != 0.0 || noise.DynamicBiasCorrelationTime() != 0.0);
    }

    LidarAdapterSetup setup_;
    detail::StepClock clock_;
    sdf::Sensor sdf_{};
    std::unique_ptr<gz::sensors::CpuLidarSensor> sensor_;
    std::uint64_t configured_period_ns_{0};
    std::uint64_t update_period_ns_{0};
    double range_min_{0.0};
    double range_max_{0.0};
    std::vector<Ray> rays_;
    std::vector<RayHit> hits_;
    std::vector<gz::sensors::CpuLidarSensor::RayResult> results_;
    std::vector<double> measured_;
    std::vector<float> ranges_;
    std::vector<float> intensities_;
    std::vector<LidarPoint> points_;
    LidarScan last_{};
    std::vector<LogColumn> columns_;
};

}  // namespace

std::unique_ptr<ILidarSensorAdapter> create_gz_lidar_sensor_adapter(const LidarAdapterSetup& setup, std::string& error)
{
    auto adapter = std::make_unique<GzLidarSensorAdapter>(setup);
    if (!adapter->initialize(error)) {
        return nullptr;
    }
    return adapter;
}

}  // namespace hakoniwa::sensor_adapter::gazebo
