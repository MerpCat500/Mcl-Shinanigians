/**
 * @file mcl.hpp
 * @author Andrew Hilton (2131N)
 * @brief Monte Carlo Localization Class
 * @version 0.1
 * @date 2025-11-28
 *
 * @copyright Copyright (c) 2025
 *
 */

#pragma once

#include <algorithm>
#include <array>
#include <iostream>
#include <memory>
#include <random>

#include "field.hpp"
#include "particle.hpp"
#include "robot.hpp"
#include "time_of_flight.hpp"

template <size_t Samples>
class Mcl
{
 private:
  // Pointer to the robot that's being localized
  std::shared_ptr<Robot> pRobot;
  Point last_robot_position;

  // Pointer to the field/environment
  std::shared_ptr<Field> pField;

  // Array of particles
  std::array<Particle, Samples> particles;
  std::array<double, Samples> cdf;

  // Resampling distribution
  std::uniform_real_distribution<double> resample_dist;

 public:
  Mcl(std::shared_ptr<Robot> robot, std::shared_ptr<Field> field)
      : pRobot(robot),
        pField(field),
        resample_dist(0.0, 1.0),
        last_robot_position(robot->get_position())
  {
    size_t index = 0;
    // Initialize particles uniformly within the environment
    for (size_t i = 0; i < sqrt(Samples); i++)
    {
      for (size_t j = 0; j < sqrt(Samples); j++)
      {
        Point p{
            (double)i * (pField->get_max_point().x / sqrt(Samples)),
            (double)j * (pField->get_max_point().y / sqrt(Samples))};

        particles[index] = Particle(p, 1.0 / Samples);

        index++;
      }
    }
  }

  void update()
  {
    // Initialize total weight for normalization
    double total_weight = 0.0;

    // Calculate the robot's change in movement
    const Point robot_position = pRobot->get_position();
    const double robot_heading = pRobot->get_heading();
    Point position_delta = robot_position - last_robot_position;

    for (Particle& particle : particles)
    {
      // Move particle based on robot's change in movement
      particle.move(position_delta);

      // Calculate weight based on time-of-flight sensor readings
      // For each sensor on the robot
      double exponent = 0.0;
      for (size_t sensor_idx = 0; sensor_idx < pRobot->get_sensor_count(); sensor_idx++)
      {
        // Get reference to the sensor
        DistanceSensor& sensor = pRobot->get_sensor(sensor_idx);

        // Get the sensor reading
        double sensor_reading = sensor.get_distance_reading();

        // Get the expected distance from the particle to the wall using the same angle as the
        // sensor
        double point_distance = pField->get_distance_to_wall(
            particle.get_position() - sensor.get_sensor_position(robot_position, robot_heading),
            sensor.get_cosine_cache(),
            sensor.get_sine_cache());

        exponent -= std::pow(sensor_reading - point_distance, 2) /
                    (2 * std::pow(sensor.get_distance_sensor_std(), 2));
      }

      particle.set_weight(std::exp(exponent));

      total_weight += particle.get_weight();
    }

    // Normalize weights to add up to 1
    for (Particle& particle : particles) { particle.normalize(total_weight); }

    // Update CDF
    cdf[0] = particles[0].get_weight();
    for (size_t i = 1; i < particles.size(); i++)
    {
      cdf[i] = cdf[i - 1] + particles[i].get_weight();
    }

    for (size_t i = 0; i < particles.size(); i++)
    {
      double random_value = resample_dist(rng());

      // Binary search to find the index where random_value exists in the CDF
      size_t index = std::lower_bound(cdf.begin(), cdf.end(), random_value) - cdf.begin();

      particles[i] = particles[index];
      particles[i].set_weight(1.0 / Samples);
    }

    last_robot_position = robot_position;
  }

  // lightweight accessors for testing
  size_t get_particle_count() const { return particles.size(); }

  // return a copy of particle at index (caller should check bounds)
  Particle get_particle(size_t idx) const { return particles[idx]; }
};