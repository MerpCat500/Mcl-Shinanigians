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
    this->point += Point{0.25, 0.125};  // Move robot for simulation purposes
    for (auto& sensor : sensors) { sensor.update(point, heading); }
  }
};