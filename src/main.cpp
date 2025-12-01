
#include <memory>

#include "field.hpp"
#include "graphic.hpp"
#include "mcl.hpp"

int main()
{
  Field field(Point{0, 0}, Point{144.0, 144.0});
  std::shared_ptr<Field> pField = std::make_shared<Field>(field);
  Robot robot(
      {60, 84},
      M_PI / 6.0,
      {DistanceSensor({0, 0}, 0.0, pField), DistanceSensor({0, 0}, M_PI / 2.0, pField)});

  Mcl<200> filter(std::make_shared<Robot>(robot), pField);

  for (int iter = 0; iter < 5; ++iter)
  {
    // run an update
    robot.update();
    filter.update();

    show_particles(filter.get_particles(), field, robot);
  }

  return 0;
}