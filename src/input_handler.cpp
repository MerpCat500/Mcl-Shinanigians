#include "input_handler.hpp"

void InputHandler::handle_input(const std::string &input)
{
  std::ostringstream log_stream;
  log_stream << "{ \"Iteration\": " << iteration << ",";
  iteration++;

  std::vector<std::string> commands = splitStr(input, command_delimiter);

  for (const auto &command : commands)
  {
    if (command == "Close") { can_close = true; }

    // Split command by tokens
    std::vector<std::string> tokens = splitStr(command, token_delimiter);
    auto command_id = tokens[0];

    // Check if command is contained in input map
    if (input_map.find(command_id) != input_map.end())
    {
      // Erase Command Identifier from tokens
      tokens.erase(tokens.begin());

      // Pass Command inputs to function to be handled there
      log_stream << '\"' << command_id << '\"' << ":" << input_map[command_id](tokens) << ",";
    }
    else { log_stream << "\"Unknown Command\":" << command_id << ","; }
  }

  log_stream << "}";

  ws->send(log_stream.str());
}