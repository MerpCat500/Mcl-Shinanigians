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
#include "random.hpp"
#include "time_of_flight.hpp"

class Robot
{
 private:
  // Robot Positional Information
  Point point;
  double heading;  // in radians

  // Distance Sensors on the robot
  std::vector<DistanceSensor> sensors;

  std::normal_distribution<double> movement_dist{0, 2};

 public:
  Robot(Point init_pos, double init_heading, std::vector<DistanceSensor> sensors)
      : point(init_pos), heading(init_heading), sensors(std::move(sensors))
  {
    this->update();
  }

  Point get_position() const { return point; }
  double get_heading() const { return heading; }

  DistanceSensor& get_sensor(size_t index) { return sensors.at(index); }
  size_t get_sensor_count() const { return sensors.size(); }
  const std::vector<DistanceSensor>& get_sensors() { return sensors; }

  void update()
  {
    this->point +=
        Point{movement_dist(rng()), movement_dist(rng())};  // Move robot for simulation purposes

    this->heading += (movement_dist(rng()) * 0.1);  // Small heading change
    
    for (auto& sensor : sensors) { sensor.update(point, heading); }
  }
};