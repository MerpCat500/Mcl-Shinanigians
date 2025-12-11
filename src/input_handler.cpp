#include "input_handler.hpp"

#include <iostream>

void InputHandler::handle_input(const std::string &input)
{
  // Process the input string
  std::cout << "Handling input: " << input << std::endl;

  std::vector<std::string> commands = splitStr(input, ';');

  for (const auto &command : commands)
  {
    // Split command by tokens
    std::vector<std::string> tokens = splitStr(command, ' ');
    auto command_id = tokens[0];

    // Check if command is contained in input map
    if (input_map.find(command_id) != input_map.end())
    {
      // Erase Command Identifier from tokens
      tokens.erase(tokens.begin());

      // Pass Command inputs to function to be handled there
      input_map[command_id](ws, tokens);
    }

    else
    {
      std::cout << "Unknown command: " << command_id << std::endl;
      ws->send("Unknown command: " + command_id);
    }

    ws->send("Received");
  }
}