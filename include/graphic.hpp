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
  std::vector<Point> error_direction_history = {};
  uint iteration = 0;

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

    plt::scatter(x_vals, y_vals, 3.0);

    // Plot robot position
    Point robot_position = pRobot->get_position();
    plt::plot(
        {robot_position.x, robot_position.x + 10.0 * std::cos(M_PI_2 - pRobot->get_heading())},
        {robot_position.y, robot_position.y + 10.0 * std::sin(M_PI_2 - pRobot->get_heading())},
        {{"marker", "."}, {"color", "red"}});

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
    // std::cout << "(" << iteration << ", " << mean_error << "),";

    error_history.push_back(mean_error);

    plt::plot(error_history);
    plt::title("Mean Particle Error Over Time");
    plt::xlabel("Iteration");
    plt::ylabel("Mean Error (inches)");
    plt::draw();
  }

  void display_error_direction()
  {
    plt::figure(3);
    plt::clf();

    Point robot_pos = pRobot->get_position();

    Point mean_error{0.0, 0.0};
    for (const auto& particle : pMcl->get_particles())
    {
      Point particle_pos = particle.get_position();

      mean_error.x += (robot_pos.x - particle_pos.x);
      mean_error.y += (robot_pos.y - particle_pos.y);
    }

    mean_error.x /= static_cast<double>(Samples);
    mean_error.y /= static_cast<double>(Samples);

    error_direction_history.push_back(mean_error);

    std::vector<double> x_vals;
    std::vector<double> y_vals;
    for (const auto& err : error_direction_history)
    {
      x_vals.push_back(err.x);
      y_vals.push_back(err.y);
    }

    plt::quiver(
        std::vector<double>(x_vals.size(), 0.0),
        std::vector<double>(y_vals.size(), 0.0),
        x_vals,
        y_vals);

    plt::title("Mean Particle Error Direction Over Time");
    plt::xlabel("X Error (inches)");
    plt::ylabel("Y Error (inches)");
    plt::draw();
  }

  void show()
  {
    display_field();
    display_error();
    // display_error_direction();

    iteration++;

    plt::pause(0.005);
  }
};
