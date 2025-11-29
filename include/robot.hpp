#pragma once

#include "distance.hpp"
#include "point.hpp"
#include "random.hpp"
#include <random>

class Robot {
    private:
      Point point;
    double heading; // in radians
      // additive Gaussian noise for sensor readings (in inches)
      std::normal_distribution<double> noise_dist;

      public:
        Robot(double init_x, double init_y, double init_heading)
        : point({init_x, init_y}), heading(init_heading), noise_dist(0.0, 25.0/25.4)
        {
        }

        Point get_position() const {return point;}
        double get_heading() const { return heading; }

        double get_right_sensor_reading() 
        {
            // right sensor is heading + 90 degrees -> heading + pi/2
            double d = get_distance_to_wall(point, std::cos(heading - M_PI_2), std::sin(heading - M_PI_2));
            return d + noise_dist(rng());
        }

        double get_forward_sensor_reading() 
        {
            double d = get_distance_to_wall(point, std::cos(heading), std::sin(heading));
            return d + noise_dist(rng());
        }
        
};