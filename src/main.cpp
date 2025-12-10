#include <memory>

#include "field.hpp"
#include "graphic.hpp"
#include "mcl.hpp"

int main()
{
  constexpr size_t Samples = 300;

  Field field(Point{0, 0}, Point{144.0, 144.0});
  std::shared_ptr<Field> pField = std::make_shared<Field>(field);
  auto pRobot = std::make_shared<Robot>(
      Point{72, 72},
      M_PI / 4.0,
      std::vector<DistanceSensor>{
          DistanceSensor({0, 0}, 0.0, pField), DistanceSensor({0, 0}, M_PI / 2.0, pField)});

  std::shared_ptr<Mcl<Samples>> filter = std::make_shared<Mcl<Samples>>(pRobot, pField);

  Graphic<Samples> graphic(pRobot, pField, filter);

  for (int iter = 0; iter < 1000; ++iter)
  {
    // run an update on the single shared robot instance
    pRobot->update();
    filter->update();

    auto particles = filter->get_particles();
    auto point_estimate = filter->get_point_estimate();

    graphic.show();
  }

  std::cin.get();

  return 0;
}