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
#include <memory>
#include <random>

#include "field.hpp"
#include "particle.hpp"
#include "random.hpp"
#include "robot.hpp"
#include "time_of_flight.hpp"

template <size_t Samples>
class Mcl
{
 private:
  // Pointer to the robot that's being localized
  std::shared_ptr<Robot> pRobot;
  Point last_robot_position;
  Point point_estimate = {0, 0};

  // Pointer to the field/environment
  std::shared_ptr<Field> pField;

  // Array of particles
  std::array<Particle, Samples> particles;
  std::array<double, Samples> cdf;

  // Resampling distribution
  std::uniform_real_distribution<double> resample_dist;

  // Motion noise distribution (reduced for better accuracy)
  std::normal_distribution<double> motion_noise_dist;

  // Roughening noise after resampling (very small)
  std::normal_distribution<double> roughening_dist;

 public:
  Mcl(std::shared_ptr<Robot> robot, std::shared_ptr<Field> field)
      : pRobot(robot),
        pField(field),
        resample_dist(0.0, 1.0),
        motion_noise_dist(0.0, 0.1),  
        roughening_dist(0.0, 0.005),  
        last_robot_position(robot->get_position())
  {
    size_t index = 0;
    // Initialize particles uniformly within the environment
    size_t grid_size = static_cast<size_t>(std::sqrt(Samples));
    for (size_t i = 0; i < grid_size; i++)
    {
      for (size_t j = 0; j < grid_size; j++)
      {
        Point p{
            j * (pField->get_max_point().x / grid_size),
            i * (pField->get_max_point().y / grid_size)};

        particles[index] = Particle(p, 1.0 / Samples);

        index++;
      }
    }
  }

  Point get_point_estimate() const { return point_estimate; }

  void update()
  {
    // Initialize total weight for normalization
    double total_weight = 0.0;

    // Calculate the robot's change in movement
    const Point robot_position = pRobot->get_position();
    const double robot_heading = pRobot->get_heading();
    Point position_delta = robot_position - last_robot_position;

    double change_magnitude =
        std::sqrt(std::pow(position_delta.x, 2) + std::pow(position_delta.y, 2));

    for (Particle& particle : particles)
    {
      // Move particle based on robot's change in movement with motion noise
      Point noisy_delta = position_delta;

      noisy_delta.x += motion_noise_dist(rng()) * change_magnitude;
      noisy_delta.y += motion_noise_dist(rng()) * change_magnitude;

      particle.move(noisy_delta);

      // Calculate weight based on time-of-flight sensor readings
      // For each sensor on the robot
      double exponent = 0.0;
      for (auto& sensor : pRobot->get_sensors())
      {
        // Get the sensor reading from the actual robot
        double sensor_reading = sensor.get_distance_reading();

        // Calculate the sensor position assuming the particle is at the same location
        // with the same heading as the robot
        Point particle_sensor_position =
            sensor.get_sensor_position(particle.get_position(), robot_heading);

        // Get the expected distance from the particle's sensor position to the wall
        double point_distance = pField->get_distance_to_wall(
            particle_sensor_position, sensor.get_cosine_cache(), sensor.get_sine_cache());

        exponent -= std::pow(sensor_reading - point_distance, 2.0) /
                    (2.0 * std::pow(sensor.get_distance_sensor_std(), 2.0));
      }

      if (exponent < -50) exponent = -50;  // clamp to avoid collapse
      particle.set_weight(std::exp(exponent));

      total_weight += particle.get_weight();
    }

    // Normalize weights to add up to 1
    point_estimate = Point{0.0, 0.0};

    for (Particle& particle : particles)
    {
      particle.normalize(total_weight);
      point_estimate += particle.get_position() * particle.get_weight();
    }

    // Calculate effective sample size for adaptive resampling
    double weight_sum_squared = 0.0;
    for (const auto& particle : particles)
    {
      double w = particle.get_weight();
      weight_sum_squared += w * w;
    }
    double n_eff = 1.0 / weight_sum_squared;

    // Only resample if effective sample size drops below threshold
    if (n_eff < Samples / 2.0)
    {
      // Build CDF
      cdf[0] = particles[0].get_weight();
      for (size_t i = 1; i < Samples; i++) { cdf[i] = cdf[i - 1] + particles[i].get_weight(); }

      // Create temporary array to avoid overwriting during resampling
      std::array<Particle, Samples> resampled_particles;

      for (size_t i = 0; i < Samples; i++)
      {
        double random_value = resample_dist(rng());  // [0, 1)

        // Find the particle whose cumulative weight exceeds the random value
        auto it = std::lower_bound(cdf.begin(), cdf.end(), random_value);
        size_t index = std::distance(cdf.begin(), it);

        // Handle edge case where random_value >= cdf[last]
        if (index >= Samples) index = Samples - 1;

        resampled_particles[i] = particles[index];
        resampled_particles[i].set_weight(1.0 / Samples);

        // Add small roughening noise to maintain diversity
        Point pos = resampled_particles[i].get_position();
        pos.x += roughening_dist(rng());
        pos.y += roughening_dist(rng());
        resampled_particles[i].set_position(pos);
      }

      // Copy resampled particles back
      particles = resampled_particles;
    }

    last_robot_position = robot_position;
  }

  // lightweight accessors for testing
  size_t get_particle_count() const { return Samples; }

  // return a copy of particle at index (caller should check bounds)
  Particle get_particle(size_t idx) const { return particles[idx]; }

  const std::array<Particle, Samples>& get_particles() { return particles; }
};