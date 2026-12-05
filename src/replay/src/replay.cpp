#include <algorithm>
#include <cstdlib>
#include <filesystem>
// CHANGED: removed unused #include <iostream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

// WRITTEN BY HUMAN (Noah Ginzburg)

namespace fs = std::filesystem;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("open_bag");

  // default is REPLAY_BAG_DIR (src/replay/bags, set in CMakeLists.txt)
  // instead of current_path()/bags, so it works no matter which directory you
  // run from
  auto bag_dir =
      node->declare_parameter<std::string>("bag_dir", REPLAY_BAG_DIR);
  auto bag = node->declare_parameter<std::string>("bag", "");
  auto app = node->declare_parameter<std::string>("app", "foxglove-studio");

  std::vector<std::string> files; // Create an empty vector
  std::string mcap = "";
  std::string found = "";

  // Standard c++ file io to read files
  if (fs::exists(bag_dir) && fs::is_directory(bag_dir))
  {
    for (const auto &entry : fs::directory_iterator(bag_dir))
    {
      if (entry.is_directory())
      {
        // shorthand filename
        std::string fn = entry.path().filename().string();

        // 2. Append each filename to the end of the vector
        files.push_back(fn);
        if (fn == bag)
        {
          // folder: bags/<name>/<name>_0.mcap (was bags/<name>_0.mcap)
          found = (entry.path() / (fn + "_0.mcap")).string();
          RCLCPP_INFO(node->get_logger(), "Found specified bag");
        }
      }
    }
  }

  if (files.empty())
  {
    RCLCPP_ERROR(node->get_logger(), "No bags found. Shutting down.");
    rclcpp::shutdown();
    return 1;
  }
  else
  {

    std::sort(files.begin(), files.end());
    mcap = (fs::path(bag_dir) / files.back() / (files.back() + "_0.mcap"))
               .string();

    if (bag != "" && found == "")
    {
      RCLCPP_ERROR(node->get_logger(),
                   "Specified bag not found. Shutting down.");
      rclcpp::shutdown();
      return 1;
    }

    else if (bag != "")
    {
      mcap = found;
    }
  }

  if (!fs::exists(mcap))
  {
    RCLCPP_ERROR(node->get_logger(), "No .mcap file at %s. Shutting down.",
                 mcap.c_str());
    rclcpp::shutdown();
    return 1;
  }

  RCLCPP_INFO(node->get_logger(), "Opening %s", mcap.c_str());

  // start Foxglove in the background (&) so this node can exit
  std::string cmd = app + " \"" + mcap + "\" &";
  std::system(cmd.c_str());

  rclcpp::shutdown();
  return 0;
}