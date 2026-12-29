// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "sensor_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "core_sim/error.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Vector = NavigationFilter::Vector;
using Rotation = NavigationFilter::Rotation;

constexpr double kDegrees = M_PI / 180;
constexpr double kMetersPerPascal = 0.0832;  // At sea level
constexpr int k3dFix = 3;

// The filter expects at least this much noise (standard deviations), because it
// does not know everything about the sensors and the flight
constexpr double kGpsNoise = 0.01;              // m
constexpr double kGpsSpeedNoise = 0.02;         // m/s
constexpr double kGpsDrift = 1.0;               // m, under an open sky
constexpr double kGpsDriftLasts = 10;           // s, beside walls
constexpr double kBarometerNoise = 0.05;        // m
constexpr double kHeadingNoise = 2 * kDegrees;  // for each reading
constexpr double kRestNoise = 0.01;             // m/s, for each step
constexpr double kDistanceNoise = 0.02;         // m
constexpr double kUnevenGround = 0.01;          // m, for each m of distance
constexpr double kFlowNoise = 0.05;             // rad/s

// A fix changes the position over this time instead of at once. Otherwise it
// would look as if the robot jumped.
constexpr double kBlendTime = 0.25;  // s
constexpr double kFarOff = 1;        // m, then it jumps after all

// The motors shake the IMU, and that should not make the controllers nervous.
// They get the turn rate without what is faster than this, as in PX4. A turn to
// another heading takes the most power for the least effect and is slow anyway.
constexpr double kTurnRateCutoff[] = {40, 40, 10};  // Hz

// So old a position from another program may be
constexpr double kLongestDelay = 1;  // s

// Without anything else that tells the height, the ground below counts as a
// floor. Its height only changes so much after flying one meter.
constexpr double kFloorWalk = 0.03;  // m

// What the IMU does not feel is told to the filter if it is more than this
constexpr float kUnfeltSpeed = 0.05f;           // m/s
constexpr double kUnfeltTurn = 0.5 * kDegrees;  // rad
constexpr float kJump = 0.1f;                   // m, was put somewhere else

// It rests if it is slower than this for a while
constexpr float kRestSpeed = 0.001f;  // m/s
constexpr TimeNano kRestTime = 200'000'000;

// How far something with this standard deviation wanders in the first second,
// if it changes over `time_constant` seconds
double GetWalk(double sigma, double time_constant) {
  return sigma * std::sqrt(2 / std::max(time_constant, 1.0));
}

double GetWorst(const Vector3& bias, double sigma) {
  return std::hypot(bias.cwiseAbs().maxCoeff(), sigma);
}

Rotation ToRotation(const Vector& turn) {
  const double angle = turn.norm();
  if (angle == 0) return Rotation::Identity();
  return Rotation(Eigen::AngleAxisd(angle, turn / angle));
}

NavigationFilter::Mount ToMount(const Transform& origin) {
  return Eigen::Translation3d(origin.translation_.cast<double>()) *
         origin.rotation_.cast<double>().normalized();
}

// Up to 20 degrees off, as for PX4
bool LooksDown(const Transform& origin) {
  return ToMount(origin).linear()(2, 0) > 0.94;
}

}  // namespace

SensorEstimator::SensorEstimator(const Robot& robot, PositionSource source)
    : robot_(robot), source_(source), filter_(NavigationFilter::Errors()) {
  const bool needs_gps = source == PositionSource::kGps;
  for (const auto& sensor_ref : robot.GetSensors()) {
    const Sensor& sensor = sensor_ref.get();
    if (!sensor.IsEnabled()) continue;
    // The first one of each kind
    if (sensor.GetType() == SensorType::kImu && imu_ == nullptr)
      imu_ = static_cast<const Imu*>(&sensor);
    else if (sensor.GetType() == SensorType::kGps && gps_ == nullptr &&
             needs_gps)
      gps_ = static_cast<const Gps*>(&sensor);
    else if (sensor.GetType() == SensorType::kBarometer &&
             barometer_ == nullptr)
      barometer_ = static_cast<const Barometer*>(&sensor);
    else if (sensor.GetType() == SensorType::kMagnetometer &&
             magnetometer_ == nullptr)
      magnetometer_ = static_cast<const Magnetometer*>(&sensor);
    else if (sensor.GetType() == SensorType::kOpticalFlow && flow_ == nullptr) {
      const auto& flow = static_cast<const OpticalFlowSensor&>(sensor);
      if (LooksDown(flow.GetOpticalFlowSettings().origin)) flow_ = &flow;
    } else if (sensor.GetType() == SensorType::kDistanceSensor &&
               distance_ == nullptr) {
      const auto& distance = static_cast<const DistanceSensor&>(sensor);
      if (LooksDown(distance.GetDistanceSensorSettings().origin))
        distance_ = &distance;
    }
  }

  const bool needs_flow = source == PositionSource::kOpticalFlow;
  std::string missing;
  if (imu_ == nullptr)
    missing = "IMU";
  else if (needs_gps && gps_ == nullptr)
    missing = "GPS";
  else if (needs_flow && flow_ == nullptr)
    missing = "optical flow sensor that looks down";
  else if (needs_flow && distance_ == nullptr)
    missing = "distance sensor that looks down";
  if (!missing.empty()) {
    throw Error(std::string("'fly-on-sensors' needs an IMU") +
                (needs_gps ? " and a GPS" : "") +
                (needs_flow ? ", and an optical flow sensor and a distance "
                              "sensor that look down"
                            : "") +
                ", but robot '" + robot.GetID() + "' has no enabled " +
                missing + " in its 'sensors'.");
  }
  if (flow_ == nullptr || distance_ == nullptr) {
    flow_ = nullptr;
    distance_ = nullptr;
  }
  if (magnetometer_ != nullptr &&
      magnetometer_->GetMagnetometerSettings().scale_factor <= 0) {
    throw Error(
        "'fly-on-sensors' needs a compass that shows the field, but "
        "the 'scale-factor' of the magnetometer of robot '" +
        robot.GetID() + "' is not above zero.");
  }
  filter_ = NavigationFilter(GetErrors());
}

NavigationFilter::Errors SensorEstimator::GetErrors() const {
  NavigationFilter::Errors errors;
  const auto at_least = [](double& error, double setting) {
    error = std::max(error, setting);
  };
  const auto& accelerometer = imu_->GetImuSettings().accelerometer;
  at_least(errors.acceleration_noise, accelerometer.velocity_random_walk);
  at_least(
      errors.acceleration_bias,
      GetWorst(accelerometer.turn_on_bias, accelerometer.turn_on_bias_sigma));
  at_least(errors.acceleration_bias_walk,
           accelerometer.bias_stability / std::sqrt(accelerometer.tau));
  const auto& gyro = imu_->GetImuSettings().gyro;
  at_least(errors.turn_rate_noise, gyro.angle_random_walk);
  at_least(errors.turn_rate_bias,
           GetWorst(gyro.turn_on_bias, gyro.turn_on_bias_sigma));
  at_least(errors.turn_rate_bias_walk,
           gyro.bias_stability / std::sqrt(gyro.tau));

  if (source_ == PositionSource::kExternal)
    errors.longest_delay = kLongestDelay;
  if (gps_ != nullptr) {
    const auto& gps = gps_->GetGpsSettings();
    at_least(errors.gps_walk, GetWalk(gps.horizontal_drift_sigma,
                                      gps.horizontal_drift_time_constant));
    errors.gps_height_drift = gps.vertical_drift_sigma;
    errors.gps_height_drift_time = gps.vertical_drift_time_constant;
    errors.longest_delay = gps.update_latency;
  }
  if (flow_ != nullptr) {
    // It is told at the end of a measurement
    const float frequency = flow_->GetOpticalFlowSettings().report_frequency;
    if (frequency > 0) at_least(errors.longest_delay, 1 / frequency);
    if (gps_ == nullptr && barometer_ == nullptr)
      errors.ground_walk = kFloorWalk;
  }
  errors.longest_delay += 0.1;

  if (barometer_ != nullptr) {
    const auto& barometer = barometer_->GetBarometerSettings();
    at_least(errors.barometer_walk,
             GetWalk(barometer.pressure_factor_sigma *
                         EarthUtils::kSeaLevelPressure * kMetersPerPascal,
                     barometer.pressure_factor_tau));
  }
  return errors;
}

void SensorEstimator::Start(const Kinematics& truth) {
  now_ = moved_at_ = SimClock::Get()->NowSimNanos();
  last_truth_ = truth;
  {
    std::lock_guard<std::mutex> lock(external_lock_);
    start_time_ = now_;
    external_positions_.clear();
  }
  is_told_heading_ = false;

  NavigationFilter::State state;
  state.position = truth.pose.position.cast<double>();
  state.velocity = truth.twist.linear.cast<double>();
  state.acceleration = truth.GetTotalAccels().linear.cast<double>();
  state.orientation = truth.pose.orientation.cast<double>().normalized();
  state.angular_velocity = truth.twist.angular.cast<double>();
  filter_.Start(now_, state);
  turn_rate_ = state.angular_velocity;
  turn_rate_change_.setZero();

  if (magnetometer_ != nullptr) {
    const Vector3 field = magnetometer_->GetReferenceField(
        robot_.GetEnvironment().env_info.geo_point);
    magnetic_heading_ = std::atan2(field.y(), field.x());
    const auto& settings = magnetometer_->GetMagnetometerSettings();
    // The scale factor only applies to the field
    const double noise =
        GetWorst(settings.noise_bias, settings.noise_sigma.maxCoeff()) /
        settings.scale_factor;
    compass_noise_ =
        std::max(kHeadingNoise, noise / std::hypot(field.x(), field.y()));
  }
  WriteEstimate(true);
}

void SensorEstimator::Update(const Kinematics& truth) {
  const TimeNano now = SimClock::Get()->NowSimNanos();
  if (now <= now_) return;
  step_ = now - now_;
  now_ = now;

  const float dt = step_ * 1e-9f;
  const Vector3 way = (last_truth_.twist.linear + truth.twist.linear) / 2 * dt;
  if ((truth.pose.position - last_truth_.pose.position - way).norm() > kJump)
    Start(truth);
  else
    AddUnfeltMotion(truth);
  last_truth_ = truth;

  ReadImu();
  if (gps_ != nullptr) ReadGps();
  ReadExternalPositions();
  if (barometer_ != nullptr) ReadBarometer();
  if (magnetometer_ != nullptr && !is_told_heading_) ReadMagnetometer();
  if (flow_ != nullptr) {
    ReadDistance();
    ReadFlow();
    if (source_ == PositionSource::kOpticalFlow && last_distance_time_ > 0 &&
        last_flow_time_ > 0)
      is_ready_ = true;
  }
  NoticeRest(truth);
  knows_speed_ = filter_.KnowsSpeed();
  WriteEstimate(false);
}

// Some physics make a robot level at once when it touches the ground. The
// simulated IMU does not feel that, but a real one would. Some also stop it
// without telling what the IMU feels then (contact_accels).
void SensorEstimator::AddUnfeltMotion(const Kinematics& truth) {
  const float dt = step_ * 1e-9f;
  const Vector3 change = truth.twist.linear - last_truth_.twist.linear -
                         truth.GetTotalAccels().linear * dt;
  const Vector3 felt_turn = (truth.twist.angular + truth.contact_spin) * dt;
  const Rotation felt = last_truth_.pose.orientation.cast<double>() *
                        ToRotation(felt_turn.cast<double>());
  const Rotation turn =
      felt.conjugate() * truth.pose.orientation.cast<double>();
  if (change.norm() > kUnfeltSpeed ||
      turn.angularDistance(Rotation::Identity()) > kUnfeltTurn)
    filter_.AddUnfeltMotion(change.cast<double>(), turn);
}

void SensorEstimator::ReadImu() {
  const ImuMessage reading = imu_->getOutput();
  if (reading.GetTimeStamp() == last_imu_time_) return;
  last_imu_time_ = reading.GetTimeStamp();

  // It comes out in the first step after its latency
  const double latency = imu_->GetImuSettings().update_latency * 1e9;
  const TimeNano measured =
      last_imu_time_ -
      static_cast<TimeNano>(std::ceil(latency / step_ - 1e-3)) * step_;
  filter_.AddMotion(measured, reading.GetLinearAcceleration().cast<double>(),
                    reading.GetAngularVelocity().cast<double>());
  if (measured > last_turn_time_) {
    SmoothTurnRate(filter_.GetState(measured).angular_velocity,
                   (measured - last_turn_time_) * 1e-9);
    last_turn_time_ = measured;
  }

  // The simulated IMU knows its heading. That would be too good to be true for
  // a robot that flies on what another program sees.
  if (magnetometer_ == nullptr && gps_ != nullptr) {
    const Rotation error = reading.GetOrientation().cast<double>() *
                           filter_.GetState(measured).orientation.conjugate();
    const Eigen::AngleAxisd turn(error);
    filter_.AddHeadingError(
        turn.angle() * turn.axis().z(),
        std::max<double>(kHeadingNoise,
                         imu_->GetImuSettings().orientation.heading_error));
  }
}

// A Butterworth filter of second order. This is what it does while the turn
// rate stays the same for `dt` seconds.
void SensorEstimator::SmoothTurnRate(const Vector& turn_rate, double dt) {
  for (int axis = 0; axis < 3; ++axis) {
    const double speed = std::sqrt(2) * M_PI * kTurnRateCutoff[axis];  // rad/s
    const double fading = std::exp(-speed * dt);
    const double cosine = std::cos(speed * dt), sine = std::sin(speed * dt);
    const double off = turn_rate_[axis] - turn_rate[axis];
    const double change = turn_rate_change_[axis] / speed;
    turn_rate_[axis] =
        turn_rate[axis] + fading * (off * (cosine + sine) + change * sine);
    turn_rate_change_[axis] =
        fading * speed * (change * (cosine - sine) - 2 * sine * off);
  }
}

void SensorEstimator::ReadGps() {
  const GpsMessage fix = gps_->getOutput();
  if (fix.GetTimeStamp() == last_gps_time_) return;
  const double pause = (fix.GetTimeStamp() - last_gps_time_) * 1e-9;
  last_gps_time_ = fix.GetTimeStamp();
  const TimeNano measured =
      static_cast<TimeNano>(fix.GetTimeUtcMillis()) * 1'000'000;
  if (fix.GetFixType() < k3dFix || measured < start_time_) return;

  const auto& settings = gps_->GetGpsSettings();
  const Vector position =
      EarthUtils::GeodeticToNed(fix.GetGeoPoint(),
                                robot_.GetEnvironment().home_geo_point)
          .cast<double>();
  // Beside walls it tells that it is less exact than usual. It is mostly wrong
  // in the same way for a while, so many fixes tell no more than one.
  const auto compare = [&settings](double told, double usual) {
    return settings.needs_open_sky && told > usual && usual > 0.0 ? told / usual
                                                                  : 1.0;
  };
  const double level = compare(fix.GetEph(), settings.eph_final);
  const double height = compare(fix.GetEpv(), settings.epv_final);
  const double fixes = std::max(kGpsDriftLasts / pause, 1.0);
  const auto get_noise = [fixes](double times, double noise, double drift) {
    return std::hypot(
        times * std::max(kGpsNoise, noise),
        (times - 1.0) * std::max(kGpsDrift, drift) * std::sqrt(fixes));
  };
  filter_.AddPosition(measured, position.x(), position.y(),
                      get_noise(level, settings.horizontal_noise_sigma,
                                settings.horizontal_drift_sigma));
  filter_.AddGpsHeight(measured, position.z(),
                       get_noise(height, settings.vertical_noise_sigma,
                                 settings.vertical_drift_sigma));
  filter_.AddVelocity(
      measured, fix.GetVelocity().cast<double>(),
      std::max(level, height) *
          std::max<double>(kGpsSpeedNoise, settings.velocity_noise_sigma));
  is_ready_ = true;
}

bool SensorEstimator::AddExternalPosition(const ExternalPosition& position) {
  const TimeNano now = SimClock::Get()->NowSimNanos();
  if (position.time > now) {
    throw Error("This position is from " + std::to_string(position.time) +
                " ns, but the simulated time is only " + std::to_string(now) +
                " ns. Use the time stamp of what it was worked out from.");
  }
  std::lock_guard<std::mutex> lock(external_lock_);
  const TimeNano oldest = now - std::llround(kLongestDelay * 1e9);
  if (position.time < std::max(start_time_, oldest)) return false;
  external_positions_.push_back(position);
  return true;
}

void SensorEstimator::ReadExternalPositions() {
  std::vector<ExternalPosition> positions;
  {
    std::lock_guard<std::mutex> lock(external_lock_);
    positions.swap(external_positions_);
  }
  for (const auto& [time, position, heading, position_noise, heading_noise] :
       positions) {
    filter_.AddPosition(time, position.at(0), position.at(1), position_noise);
    if (position.size() > 2)
      filter_.AddHeight(time, position[2], position_noise);
    if (heading) filter_.AddHeading(time, *heading, heading_noise);
    is_told_heading_ |= heading.has_value();
    is_ready_ = true;
  }
}

void SensorEstimator::ReadBarometer() {
  const BarometerMessage reading = barometer_->getOutput();
  if (reading.GetTimeStamp() == last_barometer_time_) return;
  last_barometer_time_ = reading.GetTimeStamp();
  const double noise =
      barometer_->GetBarometerSettings().uncorrelated_noise_sigma;
  filter_.AddBarometerHeight(
      now_, -reading.GetAltitude(),
      std::max(kBarometerNoise, noise * kMetersPerPascal));
}

void SensorEstimator::ReadMagnetometer() {
  const MagnetometerMessage reading = magnetometer_->getOutput();
  if (reading.GetTimeStamp() == last_magnetometer_time_) return;
  last_magnetometer_time_ = reading.GetTimeStamp();
  const auto& mount = magnetometer_->GetMagnetometerSettings().origin_setting;
  const Vector3 field = mount.rotation_ * reading.GetMagneticFieldBody();
  // Along north and east, if the estimated orientation is right
  const Vector seen = filter_.GetState(now_).orientation * field.cast<double>();
  const double error = std::remainder(
      magnetic_heading_ - std::atan2(seen.y(), seen.x()), 2 * M_PI);
  filter_.AddHeadingError(error, compass_noise_);
}

void SensorEstimator::ReadDistance() {
  const DistanceSensorMessage reading = distance_->getOutput();
  if (reading.GetTimeStamp() == last_distance_time_) return;
  last_distance_time_ = reading.GetTimeStamp();
  // It is 0 if the ground is too close, and infinite if it is too far away
  const double distance = reading.GetCurrentDistance();
  if (distance <= 0 || !std::isfinite(distance)) return;
  const auto& settings = distance_->GetDistanceSensorSettings();
  const double noise =
      std::max<double>({kDistanceNoise, settings.range_noise_sigma,
                        settings.range_noise_sigma_max});
  filter_.AddDistance(last_distance_time_, ToMount(settings.origin),
                      settings.beam_angle_deg / 2 * kDegrees, distance,
                      std::hypot(noise, kUnevenGround * distance));
}

void SensorEstimator::ReadFlow() {
  const OpticalFlowMessage reading = flow_->getOutput();
  if (reading.GetTimeStamp() != last_flow_time_) {
    last_flow_time_ = reading.GetTimeStamp();
    flows_.push_back(reading);
  }
  const auto& settings = flow_->GetOpticalFlowSettings();
  const double noise = std::max<double>(kFlowNoise, settings.flow_noise_sigma);
  for (; !flows_.empty(); flows_.pop_front()) {
    const OpticalFlowMessage& flow = flows_.front();
    const TimeNano end = flow.GetTimeStamp();
    // The IMU tells how much of the flow comes from turning
    if (end > last_turn_time_) break;
    if (flow.GetQuality() == 0) continue;
    const TimeNano start = end - std::llround(flow.GetIntegrationTime() * 1e9);
    filter_.AddFlow(start, end, ToMount(settings.origin),
                    {flow.GetFlowX(), flow.GetFlowY()},
                    noise * 255 / flow.GetQuality());
  }
}

// Real flight controllers notice that they rest on the ground because nothing
// moves them, while in flight there is always some shaking. The simulated IMU
// feels no difference between standing and a calm hover.
void SensorEstimator::NoticeRest(const Kinematics& truth) {
  if (truth.twist.linear.norm() > kRestSpeed) moved_at_ = now_;
  if (now_ - moved_at_ >= kRestTime)
    filter_.AddVelocity(now_, Vector::Zero(), kRestNoise);
}

void SensorEstimator::WriteEstimate(bool jumps) {
  const NavigationFilter::State last = state_;
  state_ = filter_.GetState(now_);
  if (!jumps) {
    const double dt = step_ * 1e-9;
    const Vector expected =
        last.position + (last.velocity + state_.velocity) / 2 * dt;
    const Vector correction = state_.position - expected;
    if (correction.norm() < kFarOff)
      state_.position = expected + std::min(dt / kBlendTime, 1.0) * correction;
  }

  estimate_.pose.position = state_.position.cast<float>();
  estimate_.pose.orientation = state_.orientation.cast<float>();
  estimate_.twist.linear = state_.velocity.cast<float>();
  estimate_.twist.angular = turn_rate_.cast<float>();
  estimate_.accels.linear = state_.acceleration.cast<float>();
  estimate_.accels.angular = Vector3::Zero();  // No sensor tells it
}

}  // namespace projectairsim
}  // namespace microsoft
