#pragma once
#include <functional>
#include <map>
#include <memory>
#include <string>

#include "easywsclient.hpp"

/**
 * @file split.hpp
 * @author Andrew Hilton (2131N)
 * @brief Function for splitting a string into tokens
 * @version 0.1
 * @date 2025-07-17
 *
 * @copyright Copyright (c) 2025
 *
 */

#pragma once

#include <sstream>
#include <string>
#include <vector>
class InputHandler
{
 private:
  std::map<std::string, std::function<std::string(std::vector<std::string>&)>>
      input_map;  // CLI map

  std::shared_ptr<easywsclient::WebSocket> ws;
  bool can_close = false;
  size_t iteration = 0;

  constexpr static char command_delimiter = ';';
  constexpr static char token_delimiter = ' ';

 public:
  InputHandler(std::shared_ptr<easywsclient::WebSocket> socket) : ws(socket) {}

  /**
   * @brief Splits a String by a Delimiter
   *
   * @param str Input String
   * @param delimiter Delimiter Character
   * @return std::vector<std::string> Vector of string tokens
   */
  inline std::vector<std::string> splitStr(const std::string& str, char delimiter)
  {
    std::vector<std::string> tokens;  // Tokens
    std::istringstream stream(str);   // Create input stream
    std::string token;                // String Holder

    // While Possible Split by the delimiter until the token is empty
    while (std::getline(stream, token, delimiter))
    {
      if (!token.empty()) { tokens.push_back(token); }
    }

    // Return vector of tokens
    return tokens;
  }

  void addCommand(std::string id, std::function<std::string(std::vector<std::string>&)> Console)
  {
    input_map[id] = Console;
  }

  void handle_input(const std::string& input);

  bool should_close() { return can_close; }
};