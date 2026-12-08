#pragma once

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <string>

/**
 * @brief Path of a strategy graph file installed with the package
 * (share/goal_strategy/strategies/<a_file_name>). Built from strategies/ in the sources.
 */
inline std::string strategyFile(const std::string& a_file_name)
{
    return ament_index_cpp::get_package_share_directory("goal_strategy") + "/strategies/"
           + a_file_name;
}
