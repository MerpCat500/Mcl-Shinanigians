/**
 * @file robot.hpp
 * @author Andrew Hilton (2131N)
 * @brief Robot Class for MCL Simulation
 * @version 0.1
 * @date 2025-11-29
 *
 * @copyright Copyright (c) 2025
 *
 */

#pragma once

#include <random>

#include "point.hpp"
#include "time_of_flight.hpp"

class Robot
{
 private:
  // Robot Positional Information
  Point point;
  double heading;  // in radians

  // Distance Sensors on the robot
  std::vector<DistanceSensor> sensors;

  std::normal_distribution<double> position_distribution{0, 0.01};
  std::normal_distribution<double> heading_distribution{0, 0.00174533 * 3.0};

  std::normal_distribution<double> velocity_distribution{0, 0.3};
  std::normal_distribution<double> angular_velocity_distribution{0, 0.3};

 public:
  Robot(Point init_pos, double init_heading, std::vector<DistanceSensor> sensors)
      : point(init_pos), heading(init_heading), sensors(std::move(sensors))
  {
    for (auto& sensor : sensors) { sensor.update(point, heading); }
  }

  Point get_position() const { return point; }
  double get_heading() const { return heading; }

  DistanceSensor& get_sensor(size_t index) { return sensors.at(index); }
  size_t get_sensor_count() const { return sensors.size(); }
  const std::vector<DistanceSensor>& get_sensors() { return sensors; }

  void update(const double dt = 0.1)
  {
    this->point +=
        Point{v(dt) * std::cos(M_PI_2 - heading) * dt, v(dt) * std::sin(M_PI_2 - heading) * dt};

    this->heading += w(dt) * dt;

    for (auto& sensor : sensors) { sensor.update(point, heading); }
  }

  double v(const double dt)
  {
    return 50;
    // return 16 + velocity_distribution(rng());
  }
  double w(const double dt)
  {
    return 1;
    // return 16 + angular_velocity_distribution(rng());
  }

  std::normal_distribution<double> get_position_noise_model() const
  {
    return position_distribution;
  }
  std::normal_distribution<double> get_heading_noise_model() const { return heading_distribution; }

  std::normal_distribution<double> get_velocity_noise_model() const
  {
    return velocity_distribution;
  }
  std::normal_distribution<double> get_angular_velocity_noise_model() const
  {
    return angular_velocity_distribution;
  }
};