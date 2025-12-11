#include <cassert>
#include <memory>

#include "easywsclient.hpp"
#include "input_handler.hpp"

int main()
{
  using easywsclient::WebSocket;
  std::shared_ptr<WebSocket> ws(WebSocket::from_url("ws://localhost:8001/"));
  InputHandler inputHandler(ws);

  inputHandler.addCommand(
      "Echo", [](std::shared_ptr<easywsclient::WebSocket> &ws, std::vector<std::string> &args) {
        std::ostringstream command;

        command << "Echo Command: ";
        for (const auto &arg : args) { command << arg << " "; }

        ws->send(command.str());
      });

  inputHandler.addCommand(
      "Update", [](std::shared_ptr<easywsclient::WebSocket> &ws, std::vector<std::string> &args) {

      });

  assert(ws);

  while (true)
  {
    ws->poll(-1);
    ws->dispatch([&inputHandler](const std::string &input) { inputHandler.handle_input(input); });
  }
  return 0;

  // constexpr size_t Samples = 300;

  // Field field(Point{0, 0}, Point{144.0, 144.0});
  // std::shared_ptr<Field> pField = std::make_shared<Field>(field);
  // auto pRobot = std::make_shared<Robot>(
  //     Point{72, 72},
  //     M_PI / 4.0,
  //     std::vector<DistanceSensor>{
  //         DistanceSensor({0, 0}, 0.0, pField), DistanceSensor({0, 0}, M_PI / 2.0, pField)});

  // std::shared_ptr<Mcl<Samples>> filter = std::make_shared<Mcl<Samples>>(pRobot, pField);

  // for (int iter = 0; iter < 1000; ++iter)
  // {
  //   // run an update on the single shared robot instance
  //   pRobot->update();
  //   filter->update();

  //   auto particles = filter->get_particles();
  //   auto point_estimate = filter->get_point_estimate();
  // }

  // std::cin.get();

  // return 0;
}