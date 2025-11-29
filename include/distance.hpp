#pragma once

#include <vector>
#include <cmath>
#include "point.hpp"


inline double get_distance_to_wall(Point point, double cached_cos, double cached_sin) 
{
    double x = point.x;
    double y = point.y; 

    double dx = cached_cos;
    double dy = cached_sin;

    std::vector<double> t_vals = {};

    double t1, t2, t3, t4;
    if (std::abs(dx) > 1e-9)
    {
        t1 = (144 - x) / dx;
        t2 = (0 - x) / dx;
        // for intersections with vertical walls (x=0 or x=144), ensure the y coordinate
        // of the intersection lies within [0,144]
        if (t1 >= 0) {
            double y_int = y + t1 * dy;
            if (y_int >= 0.0) t_vals.push_back(t1);
        }
        if (t2 >= 0) {
            double y_int = y + t2 * dy;
            if (y_int >= 0.0) t_vals.push_back(t2);
        }
    }

    
    if (std::abs(dy) > 1e-9)
    {
        t3 = (144 - y) / dy;
        t4 = (0 - y) / dy;
        // for intersections with horizontal walls (y=0 or y=144), ensure the x coordinate
        // of the intersection lies within [0,144]
        if (t3 >= 0) {
            double x_int = x + t3 * dx;
            if (x_int >= 0.0) t_vals.push_back(t3);
        }
        if (t4 >= 0) {
            double x_int = x + t4 * dx;
            if (x_int >= 0.0) t_vals.push_back(t4);
        }
    }

    double t_min = std::numeric_limits<double>::infinity();
    for (const auto& t : t_vals) 
    {
        if (t < t_min) {
            t_min = t;
        }
    }

    return t_min;
}