#pragma once

#include "field.hpp"
#include "matplotlibcpp.h"
#include "particle.hpp"
#include "robot.hpp"

template <size_t Samples>
inline void show_particles(
    const std::array<Particle, Samples>& particles, const Field& field, const Robot& robot)
{
  namespace plt = matplotlibcpp;

  plt::figure();
  
  plt::xticks(std::vector<double>{0, 24, 48, 72, 96, 120, 144});
  plt::yticks(std::vector<double>{0, 24, 48, 72, 96, 120, 144});

  plt::xlim<double>(0, field.get_max_point().x);
  plt::ylim<double>(0, field.get_max_point().y);

  std::vector<double> x_vals;
  std::vector<double> y_vals;

  for (const auto& particle : particles)
  {
    x_vals.push_back(particle.get_position().x);
    y_vals.push_back(particle.get_position().y);
  }

  plt::scatter(x_vals, y_vals, 1.0);

  // Plot robot position
  plt::scatter<double, double>(
      {robot.get_position().x}, {robot.get_position().y}, 50.0, {{"color", "red"}});

  plt::title("Particle Filter Visualization");
  plt::xlabel("X Position");
  plt::ylabel("Y Position");
  plt::show();
}