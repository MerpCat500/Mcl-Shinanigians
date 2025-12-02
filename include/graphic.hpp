#pragma once

#include "field.hpp"
#include "matplotlibcpp.h"
#include "particle.hpp"
#include "robot.hpp"

template <size_t Samples>
inline void show_particles(
    const std::array<Particle, Samples>& particles,
    Point point_estimate,
    const Field& field,
    const Robot& robot)
{
  namespace plt = matplotlibcpp;

  // Ensure interactive mode is enabled and reuse the same figure between calls
  static bool _plt_initialized = []() {
    try
    {
      plt::ion();
      plt::figure(1);
    }
    catch (...)
    {
    }
    return true;
  }();

  // Activate/reuse figure #1 and clear it for drawing
  plt::figure(1);
  plt::clf();
  plt::ion();

  plt::xticks(std::vector<double>{0.0, 24.0, 48.0, 72.0, 96.0, 120.0, 144.0});
  plt::yticks(std::vector<double>{0.0, 24.0, 48, 72, 96, 120, 144});

  plt::xlim<double>(0, field.get_max_point().x);
  plt::ylim<double>(0, field.get_max_point().y);

  // Use local vectors so they don't accumulate across calls
  std::vector<double> x_vals;
  std::vector<double> y_vals;

  for (const auto& particle : particles)
  {
    double x = particle.get_position().x;
    double y = particle.get_position().y;

    x_vals.push_back(x);
    y_vals.push_back(y);
  }

  // Plot robot position
  plt::scatter<double, double>(
      {robot.get_position().x}, {robot.get_position().y}, 50.0, {{"color", "red"}});

  plt::scatter(x_vals, y_vals, 3.0);

  plt::scatter<double, double>({point_estimate.x}, {point_estimate.y}, 10.0, {{"color", "green"}});

  plt::title("Particle Filter Visualization");
  plt::xlabel("X Position");
  plt::ylabel("Y Position");

  // Draw and pause briefly; using draw()+pause avoids creating new windows
  // each loop while remaining responsive.
  plt::draw();
  plt::pause(0.01);
}
