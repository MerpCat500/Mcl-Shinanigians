#pragma once

#include "field.hpp"
#include "matplotlibcpp.h"
#include "mcl.hpp"
#include "robot.hpp"

namespace plt = matplotlibcpp;

template <size_t Samples>
class Graphic
{
 private:
  std::shared_ptr<Robot> pRobot;
  std::shared_ptr<Field> pField;
  std::shared_ptr<Mcl<Samples>> pMcl;
  std::vector<double> error_history = {};

 public:
  Graphic(
      std::shared_ptr<Robot> robot, std::shared_ptr<Field> field, std::shared_ptr<Mcl<Samples>> mcl)
      : pRobot(robot), pField(field), pMcl(mcl)
  {
    plt::ion();
  }

  void display_field()
  {
    plt::figure(1);
    plt::clf();

    plt::xticks(std::vector<double>{0.0, 24.0, 48.0, 72.0, 96.0, 120.0, 144.0});
    plt::yticks(std::vector<double>{0.0, 24.0, 48, 72, 96, 120, 144});

    Point max_point = pField->get_max_point();

    plt::xlim<double>(0, max_point.x);
    plt::ylim<double>(0, max_point.y);

    // Use local vectors so they don't accumulate across calls
    std::vector<double> x_vals;
    std::vector<double> y_vals;

    for (const auto& particle : pMcl->get_particles())
    {
      double x = particle.get_position().x;
      double y = particle.get_position().y;

      x_vals.push_back(x);
      y_vals.push_back(y);
    }

    // Plot robot position
    Point robot_position = pRobot->get_position();
    plt::scatter<double, double>({robot_position.x}, {robot_position.y}, 50.0, {{"color", "red"}});

    plt::scatter(x_vals, y_vals, 3.0);

    Point point_estimate = pMcl->get_point_estimate();
    plt::scatter<double, double>(
        {point_estimate.x}, {point_estimate.y}, 10.0, {{"color", "green"}});

    plt::title("Particle Filter Visualization");
    plt::xlabel("X Position");
    plt::ylabel("Y Position");

    // Draw and pause briefly; using draw()+pause avoids creating new windows
    // each loop while remaining responsive.
    plt::draw();
  }

  void display_error()
  {
    plt::figure(2);
    plt::clf();

    Point robot_pos = pRobot->get_position();

    std::vector<double> errors;
    for (const auto& particle : pMcl->get_particles())
    {
      Point particle_pos = particle.get_position();

      double error = std::sqrt(
          std::pow(particle_pos.x - robot_pos.x, 2) + std::pow(particle_pos.y - robot_pos.y, 2));

      errors.push_back(error);
    }

    double mean_error =
        std::accumulate(errors.begin(), errors.end(), 0.0) / static_cast<double>(errors.size());

    error_history.push_back(mean_error);

    plt::plot(error_history);
    plt::title("Mean Particle Error Over Time");
    plt::xlabel("Iteration");
    plt::ylabel("Mean Error (inches)");
    plt::draw();
  }

  void show()
  {
    display_field();
    display_error();
    plt::pause(0.01);
  }
};
