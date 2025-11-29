#include <iostream>
#include <memory>

#include "field.hpp"
#include "mcl.hpp"

int main()
{
  Field field({0, 0}, {144.0, 144.0});
  std::shared_ptr<Field> pField = std::make_shared<Field>(field);
  Robot robot(
      {60, 84},
      M_PI / 6.0,
      {DistanceSensor({0, 0}, 0.0, pField), DistanceSensor({0, 0}, M_PI / 2.0, pField)});

  Mcl<200> filter(std::make_shared<Robot>(robot), pField);

  for (int iter = 0; iter < 5; ++iter)
  {
    // run an update
    filter.update();

    // print average particle position
    size_t sample = filter.get_particle_count();
    double x = 0.0, y = 0.0;

    // std::cout << "[";
    for (size_t i = 0; i < sample; ++i)
    {
      auto p = filter.get_particle(i);
      x += p.get_position().x;
      y += p.get_position().y;

      // std::cout << "(" << x << ", " << y << "),";
    }
    // std::cout << "]\n";

    std::cout << "avg particle pos: " << x / sample << ", " << y / sample << "\n";
  }

  // Robot robot(60, 84, M_PI/4.0);

  // std::cout << robot.get_forward_sensor_reading() << ", " << robot.get_right_sensor_reading() <<
  // "\n";

  return 0;
}