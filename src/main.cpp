#include <cassert>
#include <memory>

#include "easywsclient.hpp"
#include "input_handler.hpp"
#include "mcl.hpp"

int main()
{
  // MCL Set UP
  constexpr size_t Samples = 300;

  Field field(Point{0, 0}, Point{144.0, 144.0});
  std::shared_ptr<Field> pField = std::make_shared<Field>(field);
  auto pRobot = std::make_shared<Robot>(
      Point{72, 112},
      M_PI / 2,
      std::vector<DistanceSensor>{
          DistanceSensor({0, 0}, 0.0, pField),
          DistanceSensor({0, 0}, M_PI / 2.0, pField),
          DistanceSensor({0, 0}, -M_PI / 2.0, pField)});

  std::shared_ptr<Mcl<Samples>> filter = std::make_shared<Mcl<Samples>>(pRobot, pField);

  // Websocket Implementation
  using easywsclient::WebSocket;
  std::shared_ptr<WebSocket> ws(WebSocket::from_url("ws://localhost:8001/"));
  InputHandler inputHandler(ws);

  inputHandler.addCommand("Echo", [](std::vector<std::string> &args) -> std::string {
    std::ostringstream command;

    for (const auto &arg : args) { command << arg << " "; }

    return command.str();
  });

  inputHandler.addCommand(
      "Update", [&filter, &pRobot](std::vector<std::string> &args) -> std::string {
        std::ostringstream output;

        double dt = std::stod(args[0]);

        pRobot->update(dt);
        filter->update(dt);

        auto particles = filter->get_particles();

        auto robot_position = pRobot->get_position();
        auto robot_heading = pRobot->get_heading();

        output << "{ \"Robot\": [" << robot_position.x << "," << robot_position.y << ","
               << robot_heading << "], \"Variance\":" << filter->get_position_estimate_variance()
               << ", \"Particles\": [";

        for (auto &particle : particles)
        {
          output << "[" << particle.get_position().x << "," << particle.get_position().y << ", "
                 << particle.get_weight() << "],";
        }

        output << "]}";

        return output.str();
      });

  assert(ws);

  while (true)
  {
    ws->poll(-1);
    ws->dispatch([&inputHandler](const std::string &input) { inputHandler.handle_input(input); });
    if (inputHandler.should_close()) { break; }
  }

  return 0;
}