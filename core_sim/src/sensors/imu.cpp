// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "core_sim/sensors/imu.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "constant.hpp"
#include "core_sim/error.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/sensors/noise_model_utils.hpp"
#include "json.hpp"
#include "sensor_impl.hpp"

namespace microsoft {
namespace projectairsim {
using json = nlohmann::json;

class Imu::Loader {
 public:
  explicit Loader(Imu::Impl& impl);

  void Load(const json& json);

 private:
  static float GetPositive(const json& json, const char* name,
                           float default_value);
  static void CheckDrift(float bias_stability, float tau);

  void LoadImuSettings(const json& json);
  void LoadAccelerometerSettings(const json& json);
  void LoadGyroSettings(const json& json);
  void LoadVibrationSettings(const json& json);
  void LoadOrientationSettings(const json& json);

  Imu::Impl& impl;
};

struct ImuData {
  TimeNano time_stamp = 0;
  Quaternion orientation = Quaternion::Identity();
  Vector3 angular_velocity = Vector3::Zero();
  Vector3 linear_acceleration = Vector3::Zero();
};

// Propellers don't turn perfectly evenly. This is how far one wanders from an
// even turn in a second (rad), so the motors' vibrations don't stay in step.
constexpr float kPropellerWander = 2.0f;

// How long the accelerometer feels a hit (s), see docs/sensors/imu.md
constexpr float kHitTime = 0.01f;

// How fast the bias drifts, per square root of a second
static float GetBiasWalk(float bias_stability, float tau) {
  return bias_stability == 0.0f ? 0.0f : bias_stability / std::sqrt(tau);
}

class Imu::Impl : public SensorImpl {
 public:
  Impl(const std::string& id, bool is_enabled, const std::string& parent_link,
       const Logger& logger, const TopicManager& topic_manager,
       const std::string& parent_topic_path,
       const ServiceManager& service_manager,
       const StateManager& state_manager);

  void Load(ConfigJson config_json);

  void Initialize(const Kinematics&, const Environment&);

  const ImuParams& GetImuSettings() const;

  void OnBeginUpdate() override;

  void CreateTopics();

  void Update(const TimeNano, const TimeNano);

  void SetMotorSpeeds(const std::vector<float>& motor_speeds);

  ImuMessage getOutput();

  void RegisterServiceMethod();

  void OnEndUpdate() override;

 private:
  friend class Imu::Loader;

  // Three of the gyroscope and three of the accelerometer
  size_t GetDriftValueCount() const override { return 6; }

  void AddMotion(TimeSec dt);

  void AddVibration(TimeSec dt);

  ImuData TakeReading();

  void ApplyNoiseModel(ImuData&, const TimeSec&);

  void ApplyOrientationError(ImuData&, const TimeSec&);

  Imu::Loader loader;

  ImuParams imu_settings;

  Topic imu_kinematics_topic;
  std::vector<Topic> topics;

  struct GroundTruth {
    const Kinematics* kinematics;
    const Environment* environment;
  } ground_truth_;

  SensorNoise noise_;

  struct State {
    Vector3 accelerometer_bias;
    Vector3 gyroscope_bias;
    Vector3 orientation_error;  // Rotation vector in the world frame
  } state_;

  // What the robot did since the last reading
  struct Sum {
    Vector3 linear_acceleration = Vector3::Zero();
    Vector3 angular_velocity = Vector3::Zero();
    TimeSec time = 0;
    int steps = 0;
  } sum_;

  // The change of speed by hits that the accelerometer has yet to feel
  Vector3 unfelt_speed_ = Vector3::Zero();

  struct Motor {
    float speed = 0.0f;  // rad/s
    double angle = 0.0;  // rad
    // Where in a turn it pushes each axis: x, y, z, roll, pitch, yaw (rad)
    std::array<double, 6> offsets = {};
  };
  std::vector<Motor> motors_;

  bool has_reading_ = false;
  TimeNano next_reading_time_ = 0;
  std::deque<ImuData> coming_;  // Readings that are still on their way
  ImuData output_;
};

Imu::Imu() : Sensor(std::shared_ptr<SensorImpl>(nullptr)) {}

Imu::Imu(const std::string& id, bool is_enabled, const std::string& parent_link,
         const Logger& logger, const TopicManager& topic_manager,
         const std::string& parent_topic_path,
         const ServiceManager& service_manager,
         const StateManager& state_manager)
    : Sensor(std::shared_ptr<SensorImpl>(
          new Imu::Impl(id, is_enabled, parent_link, logger, topic_manager,
                        parent_topic_path, service_manager, state_manager))) {}

void Imu::Load(ConfigJson config_json) {
  return static_cast<Imu::Impl*>(pimpl.get())->Load(config_json);
}

void Imu::Initialize(const Kinematics& kinematics,
                     const Environment& environment) {
  static_cast<Imu::Impl*>(pimpl.get())->Initialize(kinematics, environment);
}

const ImuParams& Imu::GetImuSettings() const {
  return static_cast<Imu::Impl*>(pimpl.get())->GetImuSettings();
}

void Imu::BeginUpdate() { static_cast<Imu::Impl*>(pimpl.get())->BeginUpdate(); }

void Imu::Update(const TimeNano sim_time, const TimeNano sim_dt_nanos) {
  static_cast<Imu::Impl*>(pimpl.get())->Update(sim_time, sim_dt_nanos);
}

void Imu::SetMotorSpeeds(const std::vector<float>& motor_speeds) {
  static_cast<Imu::Impl*>(pimpl.get())->SetMotorSpeeds(motor_speeds);
}

ImuMessage Imu::getOutput() const {
  return static_cast<Imu::Impl*>(pimpl.get())->getOutput();
}

void Imu::EndUpdate() { static_cast<Imu::Impl*>(pimpl.get())->EndUpdate(); }

Imu::Impl::Impl(const std::string& id, bool is_enabled,
                const std::string& parent_link, const Logger& logger,
                const TopicManager& topic_manager,
                const std::string& parent_topic_path,
                const ServiceManager& service_manager,
                const StateManager& state_manager)
    : SensorImpl(SensorType::kImu, id, is_enabled, parent_link,
                 Constant::Component::imu, logger, topic_manager,
                 parent_topic_path, service_manager, state_manager),
      loader(*this) {
  SetTopicPath();
  CreateTopics();
}

void Imu::Impl::Load(ConfigJson config_json) {
  json json = config_json;
  loader.Load(json);
}

void Imu::Impl::Initialize(const Kinematics& kinematics,
                           const Environment& environment) {
  this->ground_truth_.kinematics = &kinematics;
  this->ground_truth_.environment = &environment;

  noise_.Seed(topic_path_, imu_settings.noise_seed);
  const auto& accelerometer = imu_settings.accelerometer;
  const auto& gyro = imu_settings.gyro;
  const auto& orientation = imu_settings.orientation;
  state_.accelerometer_bias =
      accelerometer.turn_on_bias +
      accelerometer.turn_on_bias_sigma * noise_.NextVector();
  state_.gyroscope_bias =
      gyro.turn_on_bias + gyro.turn_on_bias_sigma * noise_.NextVector();
  state_.orientation_error =
      Vector3(orientation.tilt_error, orientation.tilt_error,
              orientation.heading_error)
          .cwiseProduct(noise_.NextVector());

  sum_ = Sum();
  unfelt_speed_ = Vector3::Zero();
  motors_.clear();
  has_reading_ = false;
  next_reading_time_ = 0;
  coming_.clear();
  output_ = ImuData();
}

void Imu::Impl::CreateTopics() {
  imu_kinematics_topic = Topic("imu_kinematics", topic_path_,
                               TopicType::kPublished, 100, MessageType::kImu);
  topics.push_back(imu_kinematics_topic);
}

const ImuParams& Imu::Impl::GetImuSettings() const { return imu_settings; }

void Imu::Impl::OnBeginUpdate() {
  topic_manager_.RegisterTopic(imu_kinematics_topic);
  // last_update_time_ = SimClock::Get()->NowNanos();
  RegisterServiceMethod();
}

void Imu::Impl::Update(const TimeNano sim_time, const TimeNano sim_dt_nanos) {
  std::lock_guard<std::mutex> lock(update_lock_);
  UpdateFault(sim_time);

  const TimeSec dt = sim_dt_nanos / 1.0e9;
  AddMotion(dt);
  AddVibration(dt);
  sum_.time += dt;
  sum_.steps++;

  // At the step that is nearest to the time it is due
  if (sim_time + sim_dt_nanos / 2 >= next_reading_time_) {
    // The first reading comes out at once, so there is always one.
    ImuData reading = TakeReading();
    reading.time_stamp =
        sim_time +
        (has_reading_ ? std::llround(imu_settings.update_latency * 1.0e9) : 0);
    has_reading_ = true;
    coming_.push_back(reading);

    const TimeNano period =
        imu_settings.update_frequency > 0.0f
            ? static_cast<TimeNano>(1.0e9 / imu_settings.update_frequency)
            : 0;
    next_reading_time_ += period;
    if (next_reading_time_ <= sim_time) next_reading_time_ = sim_time + period;
  }

  while (!coming_.empty() && coming_.front().time_stamp <= sim_time) {
    ImuData reading = coming_.front();
    coming_.pop_front();
    reading.time_stamp = sim_time;
    reading.angular_velocity += GetDriftVector(0, sim_time);
    reading.linear_acceleration += GetDriftVector(3, sim_time);
    if (!Tell(reading, &output_)) continue;

    //! Publish IMU output msg
    ImuMessage imu_msg(output_.time_stamp, output_.orientation,
                       output_.angular_velocity, output_.linear_acceleration);
    topic_manager_.PublishTopic(imu_kinematics_topic, (Message&)imu_msg);
  }
}

void Imu::Impl::SetMotorSpeeds(const std::vector<float>& motor_speeds) {
  std::lock_guard<std::mutex> lock(update_lock_);
  const auto& vibration = imu_settings.vibration;
  if (vibration.accelerometer == 0.0f && vibration.gyroscope == 0.0f) return;

  if (motors_.size() != motor_speeds.size()) {
    motors_.assign(motor_speeds.size(), Motor());
    for (auto& motor : motors_) {
      for (auto& offset : motor.offsets) offset = M_PI * noise_.NextUniform();
    }
  }
  for (size_t i = 0; i < motors_.size(); ++i) {
    motors_[i].speed = std::abs(motor_speeds[i]);
  }
}

void Imu::Impl::AddMotion(TimeSec dt) {
  const auto& kinematics = *ground_truth_.kinematics;
  const Vector3& gravity = ground_truth_.environment->env_info.gravity;
  Vector3 acceleration = kinematics.accels.linear;

  // The physics stops the robot within one step when it hits something. The
  // accelerometer feels that for longer, because nothing is perfectly stiff.
  // But it always feels its weight at once, whatever carries the robot.
  if (dt > 0) {
    const float step = static_cast<float>(dt);
    if (!kinematics.contact_accels.linear.isZero(0.0f)) {
      unfelt_speed_ += step * (acceleration + kinematics.contact_accels.linear);
      acceleration.setZero();
    }
    const Vector3 felt = (1 - std::exp(-step / kHitTime)) * unfelt_speed_;
    unfelt_speed_ -= felt;
    acceleration += felt / step;
  }

  sum_.angular_velocity += kinematics.twist.angular + kinematics.contact_spin;
  sum_.linear_acceleration += PhysicsUtils::TransformVectorToBodyFrame(
      acceleration - gravity, kinematics.pose.orientation);
}

// Each motor pushes once per turn sideways, because its propeller is never
// perfectly balanced, and with every blade that passes up and down. See
// docs/sensors/imu.md
void Imu::Impl::AddVibration(TimeSec dt) {
  if (motors_.empty()) return;
  const auto& settings = imu_settings.vibration;
  const int blades = settings.propeller_blades;
  const std::array<int, 6> pushes_per_turn = {1, 1, blades, blades, blades, 1};
  const double full_speed = settings.motor_speed * 2 * M_PI / 60;  // rad/s
  // The motors' vibrations add up to the strength in the settings.
  const double share = std::sqrt(2.0 / motors_.size());

  std::array<double, 6> shaking = {};
  for (auto& motor : motors_) {
    if (motor.speed <= 0.0f) continue;
    const double turn =
        motor.speed * dt + kPropellerWander * std::sqrt(dt) * noise_.Next();
    const double strength = share * std::pow(motor.speed / full_speed, 2);
    for (int axis = 0; axis < 6; ++axis) {
      // The average of a sine over this step
      const double from =
          pushes_per_turn[axis] * motor.angle + motor.offsets[axis];
      const double angle = pushes_per_turn[axis] * turn;
      shaking[axis] +=
          strength * (std::abs(angle) > 1e-6
                          ? (std::cos(from) - std::cos(from + angle)) / angle
                          : std::sin(from));
    }
    motor.angle = std::fmod(motor.angle + turn, 2 * M_PI);
  }
  sum_.linear_acceleration +=
      settings.accelerometer * Vector3(shaking[0], shaking[1], shaking[2]);
  sum_.angular_velocity +=
      settings.gyroscope * Vector3(shaking[3], shaking[4], shaking[5]);
}

// The average since the last reading, with the errors of the sensor
ImuData Imu::Impl::TakeReading() {
  ImuData reading;
  reading.linear_acceleration = sum_.linear_acceleration / sum_.steps;
  reading.angular_velocity = sum_.angular_velocity / sum_.steps;
  reading.orientation = ground_truth_.kinematics->pose.orientation;
  ApplyNoiseModel(reading, sum_.time);
  ApplyOrientationError(reading, sum_.time);
  sum_ = Sum();
  return reading;
}

void Imu::Impl::ApplyNoiseModel(ImuData& imu_data, const TimeSec& dt) {
  //! See docs/sensors/imu.md for the math
  const float sqrt_dt = static_cast<float>(
      sqrt(std::max<TimeSec>(dt, imu_settings.min_sample_time)));
  const auto& accelerometer = imu_settings.accelerometer;
  const auto& gyro = imu_settings.gyro;

  //! Model Accelerometer noise
  //! 1. Convert velocity random walk to stddev
  imu_data.linear_acceleration +=
      accelerometer.velocity_random_walk / sqrt_dt * noise_.NextVector() +
      state_.accelerometer_bias;
  //! 2. Update bias random walk
  state_.accelerometer_bias +=
      GetBiasWalk(accelerometer.bias_stability, accelerometer.tau) * sqrt_dt *
      noise_.NextVector();

  //! Model Gyroscope noise
  //! 1. Convert angle random walk to stddev
  imu_data.angular_velocity +=
      gyro.angle_random_walk / sqrt_dt * noise_.NextVector() +
      state_.gyroscope_bias;
  //! 2. Update bias random walk
  state_.gyroscope_bias += GetBiasWalk(gyro.bias_stability, gyro.tau) *
                           sqrt_dt * noise_.NextVector();
}

// A first-order Gauss-Markov process, which keeps its size
void Imu::Impl::ApplyOrientationError(ImuData& imu_data, const TimeSec& dt) {
  const auto& settings = imu_settings.orientation;
  if (settings.tilt_error == 0.0f && settings.heading_error == 0.0f) return;

  const float angle = state_.orientation_error.norm();
  if (angle > 0.0f) {
    imu_data.orientation =
        Quaternion(AngleAxis(angle, state_.orientation_error / angle)) *
        imu_data.orientation;
  }

  const double keep = std::exp(-dt / settings.error_time_constant);
  state_.orientation_error =
      static_cast<float>(keep) * state_.orientation_error +
      static_cast<float>(std::sqrt(1 - keep * keep)) *
          Vector3(settings.tilt_error, settings.tilt_error,
                  settings.heading_error)
              .cwiseProduct(noise_.NextVector());
}

ImuMessage Imu::Impl::getOutput() {
  return ImuMessage(output_.time_stamp, output_.orientation,
                    output_.angular_velocity, output_.linear_acceleration);
}

void Imu::Impl::RegisterServiceMethod() {
  //! Note: The service method endpoint is same as the topic name
  auto unique_method_name = topic_path_ + "/" + "imu_kinematics";
  auto get_imu_data = ServiceMethod(unique_method_name, {""});
  auto get_imu_data_handler =
      get_imu_data.CreateMethodHandler(&Imu::Impl::getOutput, *this);
  service_manager_.RegisterMethod(get_imu_data, get_imu_data_handler);
}

void Imu::Impl::OnEndUpdate() {
  topic_manager_.UnregisterTopic(imu_kinematics_topic);
}

Imu::Loader::Loader(Imu::Impl& impl) : impl(impl) {}

float Imu::Loader::GetPositive(const json& json, const char* name,
                               float default_value) {
  const float value = JsonUtils::GetNumber<float>(json, name, default_value);
  if (value < 0.0f) {
    throw Error("IMU setting '" + std::string(name) + "' can't be negative.");
  }
  return value;
}

void Imu::Loader::CheckDrift(float bias_stability, float tau) {
  if (bias_stability != 0.0f && tau <= 0.0f) {
    throw Error(
        "IMU 'tau' must be above zero, because the bias drifts by "
        "'bias-stability' in that time.");
  }
}

void Imu::Loader::Load(const json& json) {
  impl.logger_.LogVerbose(impl.name_, "[%s] Loading 'imu_settings'.",
                          impl.id_.c_str());

  LoadImuSettings(json);

  impl.is_loaded_ = true;

  impl.logger_.LogVerbose(impl.name_, "[%s] 'imu_settings' loaded.",
                          impl.id_.c_str());
}

void Imu::Loader::LoadImuSettings(const json& json) {
  // Load Accelerometer settings
  auto accelerometer_settings_json =
      JsonUtils::GetJsonObject(json, Constant::Config::accelerometer);
  if (JsonUtils::IsEmpty(accelerometer_settings_json)) {
    impl.logger_.LogVerbose(
        impl.name_, "'accelerometer' missing or empty. Using defaults.");
  } else {
    LoadAccelerometerSettings(accelerometer_settings_json);
  }

  // Load Gyroscope settings
  auto gyro_settings_json =
      JsonUtils::GetJsonObject(json, Constant::Config::gyroscope);
  if (JsonUtils::IsEmpty(gyro_settings_json)) {
    impl.logger_.LogVerbose(impl.name_,
                            "'gyroscope' missing or empty. Using defaults.");
  } else {
    LoadGyroSettings(gyro_settings_json);
  }

  LoadVibrationSettings(
      JsonUtils::GetJsonObject(json, Constant::Config::vibration));
  LoadOrientationSettings(
      JsonUtils::GetJsonObject(json, Constant::Config::orientation));

  auto& settings = impl.imu_settings;
  settings.update_frequency = GetPositive(
      json, Constant::Config::update_frequency, settings.update_frequency);
  settings.update_latency = GetPositive(json, Constant::Config::update_latency,
                                        settings.update_latency);
  settings.noise_seed = JsonUtils::GetNumber<uint32_t>(
      json, Constant::Config::noise_seed, settings.noise_seed);

  impl.logger_.LogVerbose(impl.name_, "Loaded IMU");
}

void Imu::Loader::LoadVibrationSettings(const json& json) {
  auto& settings = impl.imu_settings.vibration;
  settings.accelerometer = GetPositive(json, Constant::Config::accelerometer,
                                       settings.accelerometer);
  settings.gyroscope =
      GetPositive(json, Constant::Config::gyroscope, settings.gyroscope);
  settings.motor_speed =
      GetPositive(json, Constant::Config::motor_speed, settings.motor_speed);
  settings.propeller_blades = JsonUtils::GetNumber<int>(
      json, Constant::Config::propeller_blades, settings.propeller_blades);
  if ((settings.accelerometer > 0.0f || settings.gyroscope > 0.0f) &&
      settings.motor_speed == 0.0f) {
    throw Error(
        "IMU vibration needs the 'motor-speed' at which it was measured.");
  }
  if (settings.propeller_blades < 1) {
    throw Error("IMU vibration needs at least one of 'propeller-blades'.");
  }
}

void Imu::Loader::LoadOrientationSettings(const json& json) {
  auto& settings = impl.imu_settings.orientation;
  settings.tilt_error = TransformUtils::ToRadians(
      GetPositive(json, Constant::Config::tilt_error_deg, 0.0f));
  settings.heading_error = TransformUtils::ToRadians(
      GetPositive(json, Constant::Config::heading_error_deg, 0.0f));
  settings.error_time_constant =
      GetPositive(json, Constant::Config::error_time_constant,
                  settings.error_time_constant);
  if (settings.error_time_constant == 0.0f) {
    throw Error("IMU 'error-time-constant' must be above zero.");
  }
}

void Imu::Loader::LoadAccelerometerSettings(const json& json) {
  impl.logger_.LogVerbose(impl.name_, "Loading Accelerometer.");
  impl.imu_settings.accelerometer.gravity = JsonUtils::GetNumber<float>(
      json, Constant::Config::gravity, impl.imu_settings.accelerometer.gravity);
  impl.imu_settings.accelerometer.velocity_random_walk = JsonUtils::GetNumber<float>(
      json, Constant::Config::velocity_random_walk,
      impl.imu_settings.accelerometer.velocity_random_walk);
  impl.imu_settings.accelerometer.tau = JsonUtils::GetNumber<float>(
      json, Constant::Config::tau, impl.imu_settings.accelerometer.tau);
  impl.imu_settings.accelerometer.bias_stability =
      JsonUtils::GetNumber<float>(json, Constant::Config::bias_stability,
                           impl.imu_settings.accelerometer.bias_stability);
  impl.imu_settings.accelerometer.turn_on_bias =
      JsonUtils::GetVector3(json, Constant::Config::turn_on_bias);
  impl.imu_settings.accelerometer.turn_on_bias_sigma =
      GetPositive(json, Constant::Config::turn_on_bias_sigma, 0.0f);
  CheckDrift(impl.imu_settings.accelerometer.bias_stability,
             impl.imu_settings.accelerometer.tau);

  impl.logger_.LogVerbose(impl.name_, "Accelerometer Loaded.");
}

void Imu::Loader::LoadGyroSettings(const json& json) {
  impl.logger_.LogVerbose(impl.name_, "Loading Gyroscope.");
  impl.imu_settings.gyro.angle_random_walk =
      JsonUtils::GetNumber<float>(json, Constant::Config::angle_random_walk,
                           impl.imu_settings.gyro.angle_random_walk);
  impl.imu_settings.gyro.tau = JsonUtils::GetNumber<float>(json, Constant::Config::tau,
                                                    impl.imu_settings.gyro.tau);
  impl.imu_settings.gyro.bias_stability =
      JsonUtils::GetNumber<float>(json, Constant::Config::bias_stability,
                           impl.imu_settings.gyro.bias_stability);
  impl.imu_settings.gyro.turn_on_bias =
      JsonUtils::GetVector3(json, Constant::Config::turn_on_bias);
  impl.imu_settings.gyro.turn_on_bias_sigma =
      GetPositive(json, Constant::Config::turn_on_bias_sigma, 0.0f);
  CheckDrift(impl.imu_settings.gyro.bias_stability, impl.imu_settings.gyro.tau);

  impl.logger_.LogVerbose(impl.name_, "Gyroscope loaded.");
}

}  // namespace projectairsim
}  // namespace microsoft
