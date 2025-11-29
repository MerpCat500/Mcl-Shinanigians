#include <iostream>

#include "mcl.hpp"
#include "point.hpp"

int main()
{
  // create mcl with 100 particles
  mcl filter(200);

  for (int iter = 0; iter < 5; ++iter)
  {
    // run an update
    filter.update();

    // print average particle position
    size_t sample = /*  */ filter.get_particle_count();
    double x = 0.0, y = 0.0;

    std::cout << "[";
    for (size_t i = 0; i < sample; ++i)
    {
      auto p = filter.get_particle(i);
      x = p.get_position().x;
      y = p.get_position().y;

      std::cout << "(" << x << ", " << y << "),";
    }
    std::cout << "]\n";

    // std::cout << "avg particle pos: " << x / sample << ", " << y / sample << "\n";
  }

  // Robot robot(60, 84, M_PI/4.0);

  // std::cout << robot.get_forward_sensor_reading() << ", " << robot.get_right_sensor_reading() <<
  // "\n";

  return 0;
}