#pragma once

/**
 * @file graphLoader.h
 * @brief Build the Etape graph of a year from a YAML file (strategies/coupe20XX.yaml).
 *
 * The file holds the geometry and topology of the graph (positions, poses, edges, gating,
 * boosts). The logic (scores, stock, actuators) stays in the coupe20XX.cpp. See the README
 * ("Editing the strategy graph") for the format, and tools/graph_editor/index.html for the
 * graphical editor.
 */

#include "krabilib/pose.h"

#include <yaml-cpp/yaml.h>

#include <functional>
#include <map>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

class MediumLevelAction;
class StrategieV3;

namespace krabi_graph
{

/** @brief Named constants, already resolved for the current color */
using Constants = std::map<std::string, double>;

/** @brief Error while reading a graph file. The message starts with "file:line:column: " */
class GraphLoadError : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

/**
 * @brief Evaluate an arithmetic expression such as "-1.0 + reach" or "pi / 2 + offset_GD".
 *
 * Grammar: numbers, identifiers (constants, and "pi"), + - * /, unary + and -, parentheses.
 * The JS editor (tools/graph_editor/index.html) implements exactly the same grammar.
 *
 * @throws std::invalid_argument on a syntax error or an unknown identifier
 */
double evalExpression(const std::string& expression, const Constants& constants);

/** @brief Maps a type name used in the file ("CARRIERE_PIERRES") to the C++ action to build */
class ActionRegistry
{
public:
    /** @param goal pose the robot goes to (already mirrored for the color)
     *  @param area center of the game element (already mirrored for the color)
     *  @param params the free "params" map of the node (an empty map if absent) */
    using Factory = std::function<
      MediumLevelAction*(const Pose& goal, const Pose& area, const YAML::Node& params)>;

    void add(const std::string& type, Factory factory);

    /** @brief Register an action built with the usual T(Pose goal, Pose area_center) */
    template<class T>
    void add(const std::string& type)
    {
        add(type,
            [](const Pose& goal, const Pose& area, const YAML::Node&) -> MediumLevelAction*
            { return new T(goal, area); });
    }

    bool has(const std::string& type) const;
    const Factory& get(const std::string& type) const;
    std::vector<std::string> types() const;

private:
    std::map<std::string, Factory> m_factories;
};

/** @brief Result of loading a graph */
struct LoadedGraph
{
    /** @brief id in the file -> Etape number */
    std::map<std::string, int> ids;
    /** @brief Etape number of the garage */
    int garage = -1;
    /** @brief Constants resolved for the current color, usable from C++ after loading */
    Constants constants;
};

/**
 * @brief Create the Etapes described by the YAML file, in the order of the file.
 *
 * The x/y coordinates go through strat.positionC() (mirroring for the color), the angles are
 * used as is. The global Etape table is grown if it is too small.
 *
 * @throws GraphLoadError with the file, line and column of the problem
 */
LoadedGraph loadGraphFile(const std::string& path,
                          StrategieV3& strat,
                          const ActionRegistry& registry);

/** @brief Same as loadGraphFile, from a string (for the tests) */
LoadedGraph loadGraphString(const std::string& yaml,
                            StrategieV3& strat,
                            const ActionRegistry& registry,
                            const std::string& source_name = "<string>");

/**
 * @brief Write a deterministic, line-per-Etape text dump of the current global graph.
 *
 * Used by the golden tests and handy to debug ("what did the loader build?").
 */
void dumpGraph(std::ostream& os);

} // namespace krabi_graph
