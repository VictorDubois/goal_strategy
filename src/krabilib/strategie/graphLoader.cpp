#include "krabilib/strategie/graphLoader.h"

#include "krabilib/strategie/etape.h"
#include "krabilib/strategie/mediumLevelAction.h"
#include "krabilib/strategie/strategiev3.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <set>
#include <sstream>

namespace krabi_graph
{

// ---------------------------------------------------------------------------------------------
// Expressions
// ---------------------------------------------------------------------------------------------
namespace
{

/** Recursive-descent parser. Keep in sync with evalExpression() in tools/graph_editor. */
class ExpressionParser
{
public:
    ExpressionParser(const std::string& s, const Constants& c)
      : m_s(s)
      , m_c(c)
    {
    }

    double parse()
    {
        double v = parseSum();
        skipSpaces();
        if (m_i != m_s.size())
        {
            fail(std::string("unexpected '") + m_s[m_i] + "'");
        }
        return v;
    }

private:
    const std::string& m_s;
    const Constants& m_c;
    size_t m_i = 0;

    [[noreturn]] void fail(const std::string& what) const
    {
        throw std::invalid_argument("in expression \"" + m_s + "\": " + what);
    }

    void skipSpaces()
    {
        while (m_i < m_s.size() && std::isspace(static_cast<unsigned char>(m_s[m_i])))
        {
            m_i++;
        }
    }

    bool accept(char c)
    {
        skipSpaces();
        if (m_i < m_s.size() && m_s[m_i] == c)
        {
            m_i++;
            return true;
        }
        return false;
    }

    double parseSum()
    {
        double v = parseProduct();
        while (true)
        {
            if (accept('+'))
                v += parseProduct();
            else if (accept('-'))
                v -= parseProduct();
            else
                return v;
        }
    }

    double parseProduct()
    {
        double v = parseUnary();
        while (true)
        {
            if (accept('*'))
            {
                v *= parseUnary();
            }
            else if (accept('/'))
            {
                double d = parseUnary();
                if (d == 0)
                    fail("division by zero");
                v /= d;
            }
            else
            {
                return v;
            }
        }
    }

    double parseUnary()
    {
        if (accept('-'))
            return -parseUnary();
        if (accept('+'))
            return parseUnary();
        return parsePrimary();
    }

    double parsePrimary()
    {
        skipSpaces();
        if (m_i >= m_s.size())
            fail("unexpected end");

        if (accept('('))
        {
            double v = parseSum();
            if (!accept(')'))
                fail("missing ')'");
            return v;
        }

        char c = m_s[m_i];
        if (std::isdigit(static_cast<unsigned char>(c)) || c == '.')
        {
            return parseNumber();
        }
        if (std::isalpha(static_cast<unsigned char>(c)) || c == '_')
        {
            size_t start = m_i;
            while (m_i < m_s.size()
                   && (std::isalnum(static_cast<unsigned char>(m_s[m_i])) || m_s[m_i] == '_'))
            {
                m_i++;
            }
            std::string name = m_s.substr(start, m_i - start);
            auto it = m_c.find(name);
            if (it != m_c.end())
                return it->second;
            if (name == "pi")
                return M_PI;
            fail("unknown constant '" + name + "'");
        }
        fail(std::string("unexpected '") + c + "'");
    }

    // [0-9]* ('.' [0-9]*)? ([eE] [+-]? [0-9]+)?
    double parseNumber()
    {
        size_t start = m_i;
        bool digits = false;
        while (m_i < m_s.size() && std::isdigit(static_cast<unsigned char>(m_s[m_i])))
        {
            m_i++;
            digits = true;
        }
        if (m_i < m_s.size() && m_s[m_i] == '.')
        {
            m_i++;
            while (m_i < m_s.size() && std::isdigit(static_cast<unsigned char>(m_s[m_i])))
            {
                m_i++;
                digits = true;
            }
        }
        if (!digits)
            fail("bad number");
        if (m_i < m_s.size() && (m_s[m_i] == 'e' || m_s[m_i] == 'E'))
        {
            size_t save = m_i++;
            if (m_i < m_s.size() && (m_s[m_i] == '+' || m_s[m_i] == '-'))
                m_i++;
            if (m_i < m_s.size() && std::isdigit(static_cast<unsigned char>(m_s[m_i])))
            {
                while (m_i < m_s.size() && std::isdigit(static_cast<unsigned char>(m_s[m_i])))
                    m_i++;
            }
            else
            {
                m_i = save; // not an exponent, let the caller report the 'e'
            }
        }
        return std::stod(m_s.substr(start, m_i - start));
    }
};

} // namespace

double evalExpression(const std::string& expression, const Constants& constants)
{
    return ExpressionParser(expression, constants).parse();
}

// ---------------------------------------------------------------------------------------------
// Registry
// ---------------------------------------------------------------------------------------------
void ActionRegistry::add(const std::string& type, Factory factory)
{
    m_factories[type] = std::move(factory);
}

bool ActionRegistry::has(const std::string& type) const
{
    return m_factories.count(type) > 0;
}

const ActionRegistry::Factory& ActionRegistry::get(const std::string& type) const
{
    return m_factories.at(type);
}

std::vector<std::string> ActionRegistry::types() const
{
    std::vector<std::string> l_types;
    for (const auto& l_pair : m_factories)
        l_types.push_back(l_pair.first);
    return l_types;
}

// ---------------------------------------------------------------------------------------------
// Loader
// ---------------------------------------------------------------------------------------------
namespace
{

const std::map<std::string, Etape::EtapeType> BUILTIN_TYPES = {
    { "DEPART", Etape::DEPART },
    { "POINT_PASSAGE", Etape::POINT_PASSAGE },
};

class Loader
{
public:
    Loader(const std::string& source, StrategieV3& strat, const ActionRegistry& registry)
      : m_source(source)
      , m_strat(strat)
      , m_registry(registry)
    {
    }

    LoadedGraph load(const YAML::Node& root)
    {
        if (!root.IsMap())
            fail(root, "the file must be a map (year, constants, garage, nodes, edges...)");
        checkKeys(root,
                  { "year", "table", "constants", "garage", "nodes", "edges", "editor" },
                  "top level");

        readConstants(root["constants"]);

        const YAML::Node nodes = root["nodes"];
        if (!nodes || !nodes.IsSequence() || nodes.size() == 0)
            fail(root, "'nodes' must be a non-empty list");

        // First pass: ids, so that any node can reference any other
        for (const auto& node : nodes)
        {
            if (!node.IsMap())
                fail(node, "a node must be a map");
            std::string id = readString(node, "id", true);
            if (m_result.ids.count(id) || m_pending_ids.count(id))
                fail(node["id"], "duplicate id '" + id + "'");
            m_pending_ids.insert(id);
        }

        // Make room in the global table (Etape writes there without bound check)
        size_t needed = Etape::getTotalEtapes() + nodes.size();
        if (Etape::getTableauEtapesTotal().size() < needed)
            Etape::initTableauEtapeTotal(static_cast<int>(needed));

        for (const auto& node : nodes)
            createNode(node);

        for (const auto& node : nodes)
            applyGating(node);

        const YAML::Node edges = root["edges"];
        if (edges)
        {
            if (!edges.IsSequence())
                fail(edges, "'edges' must be a list of [a, b] or [a, b, oneway]");
            for (const auto& edge : edges)
                createEdge(edge);
        }

        const YAML::Node garage = root["garage"];
        if (!garage)
            fail(root, "missing 'garage' (id of the node the robot goes back to)");
        m_result.garage = idOf(garage);

        return m_result;
    }

private:
    std::string m_source;
    StrategieV3& m_strat;
    const ActionRegistry& m_registry;
    LoadedGraph m_result;
    std::set<std::string> m_pending_ids;

    std::string where(const YAML::Node& n) const
    {
        std::ostringstream os;
        os << m_source;
        const YAML::Mark mark = n.Mark();
        if (!mark.is_null())
            os << ":" << mark.line + 1 << ":" << mark.column + 1;
        return os.str();
    }

    [[noreturn]] void fail(const YAML::Node& n, const std::string& what) const
    {
        throw GraphLoadError(where(n) + ": " + what);
    }

    void checkKeys(const YAML::Node& map,
                   const std::set<std::string>& allowed,
                   const std::string& context) const
    {
        for (const auto& kv : map)
        {
            std::string key = kv.first.as<std::string>();
            if (!allowed.count(key))
            {
                std::string list;
                for (const auto& a : allowed)
                    list += (list.empty() ? "" : ", ") + a;
                fail(kv.first,
                     "unknown key '" + key + "' in " + context + " (allowed: " + list + ")");
            }
        }
    }

    std::string readString(const YAML::Node& map, const std::string& key, bool required) const
    {
        const YAML::Node n = map[key];
        if (!n)
        {
            if (required)
                fail(map, "missing '" + key + "'");
            return "";
        }
        if (!n.IsScalar())
            fail(n, "'" + key + "' must be a string");
        return n.Scalar();
    }

    double readValue(const YAML::Node& n) const
    {
        if (!n.IsScalar())
            fail(n, "expected a number or an expression");
        try
        {
            return evalExpression(n.Scalar(), m_result.constants);
        }
        catch (const std::invalid_argument& e)
        {
            fail(n, e.what());
        }
    }

    void readConstants(const YAML::Node& constants)
    {
        if (!constants)
            return;
        if (!constants.IsMap())
            fail(constants, "'constants' must be a map");
        for (const auto& kv : constants)
        {
            std::string name = kv.first.as<std::string>();
            if (name == "pi")
                fail(kv.first, "'pi' is predefined");
            const YAML::Node& value = kv.second;
            double v;
            if (value.IsMap())
            {
                checkKeys(value, { "yellow", "blue" }, "constant '" + name + "'");
                if (!value["yellow"] || !value["blue"])
                    fail(value, "constant '" + name + "' needs both 'yellow' and 'blue'");
                v = readValue(value[m_strat.isYellow() ? "yellow" : "blue"]);
            }
            else
            {
                v = readValue(value);
            }
            m_result.constants[name] = v; // later constants can use earlier ones
        }
    }

    /** [x, y] or [x, y, theta]. x and y are mirrored by positionC, theta is not */
    Pose readPose(const YAML::Node& n, bool with_angle) const
    {
        if (!n.IsSequence() || n.size() < 2 || n.size() > (with_angle ? 3u : 2u))
            fail(n, with_angle ? "expected [x, y, theta]" : "expected [x, y]");
        double x = readValue(n[0]);
        double y = readValue(n[1]);
        double theta = n.size() == 3 ? readValue(n[2]) : 0.;
        return Pose(m_strat.positionC(x, y), Angle(theta));
    }

    int idOf(const YAML::Node& n) const
    {
        if (!n.IsScalar())
            fail(n, "expected a node id");
        auto it = m_result.ids.find(n.Scalar());
        if (it == m_result.ids.end())
            fail(n, "unknown node id '" + n.Scalar() + "'");
        return it->second;
    }

    void createNode(const YAML::Node& node)
    {
        checkKeys(node,
                  { "id",
                    "type",
                    "name",
                    "pos",
                    "goal",
                    "area",
                    "params",
                    "active",
                    "boost",
                    "linked",
                    "activate_after",
                    "fin_action",
                    "linked_liaison" },
                  "node");

        std::string id = readString(node, "id", true);
        std::string type = readString(node, "type", false);
        if (type.empty())
            type = "POINT_PASSAGE";
        std::string name = readString(node, "name", false);
        if (name.empty())
            name = id;

        int idx = ETAPE_INVALID_IDX;
        auto builtin = BUILTIN_TYPES.find(type);
        if (builtin != BUILTIN_TYPES.end())
        {
            if (node["goal"] || node["area"] || node["params"])
                fail(node, type + " has a 'pos', not 'goal'/'area'/'params'");
            if (!node["pos"])
                fail(node, "missing 'pos' for '" + id + "'");
            idx
              = Etape::makeEtape(readPose(node["pos"], false).getPosition(), name, builtin->second);
        }
        else if (m_registry.has(type))
        {
            if (node["pos"])
                fail(node["pos"], "an action has a 'goal' (and an optional 'area'), not a 'pos'");
            if (!node["goal"])
                fail(node, "missing 'goal' for '" + id + "'");
            Pose goal = readPose(node["goal"], true);
            Pose area = node["area"] ? readPose(node["area"], true) : goal;
            YAML::Node params = node["params"] ? node["params"] : YAML::Node(YAML::NodeType::Map);
            MediumLevelAction* action = nullptr;
            try
            {
                action = m_registry.get(type)(goal, area, params);
            }
            catch (const std::exception& e)
            {
                fail(node, "cannot build " + type + ": " + e.what());
            }
            if (!action)
                fail(node, "the factory of " + type + " returned null");
            idx = Etape::makeEtape(action, name);
        }
        else
        {
            std::string known = "DEPART, POINT_PASSAGE";
            for (const auto& t : m_registry.types())
                known += ", " + t;
            fail(node["type"], "unknown type '" + type + "' (known: " + known + ")");
        }

        if (idx == ETAPE_INVALID_IDX)
            fail(node, "cannot create the etape '" + id + "'");
        m_result.ids[id] = idx;
    }

    std::vector<int> readIdList(const YAML::Node& n) const
    {
        std::vector<int> l_ids;
        if (!n)
            return l_ids;
        if (n.IsScalar())
        {
            l_ids.push_back(idOf(n));
            return l_ids;
        }
        if (!n.IsSequence())
            fail(n, "expected a list of node ids");
        for (const auto& item : n)
            l_ids.push_back(idOf(item));
        return l_ids;
    }

    void applyGating(const YAML::Node& node)
    {
        Etape* e = Etape::get(m_result.ids.at(node["id"].Scalar()));

        if (node["active"])
        {
            bool active;
            if (!YAML::convert<bool>::decode(node["active"], active))
                fail(node["active"], "'active' must be true or false");
            if (!active)
                e->desactive();
        }
        if (node["boost"])
            e->setBoostManuelDeScore(static_cast<float>(readValue(node["boost"])));
        for (int other : readIdList(node["linked"]))
            e->addEtapeLieeParFinirEtape(other);
        for (size_t i = 0; i < readIdList(node["linked_liaison"]).size(); i += 2)
        {
            e->addLiaisonARetirerApresFinirEtape(std::pair<int, int>(
              readIdList(node["linked_liaison"])[i], readIdList(node["linked_liaison"])[i + 1]));
        }
        for (int other : readIdList(node["activate_after"]))
            e->addEtapeActiveApres(other);
        if (node["fin_action"])
            e->setNumeroEtapeFinAction(idOf(node["fin_action"]));
    }

    void createEdge(const YAML::Node& edge)
    {
        if (!edge.IsSequence() || edge.size() < 2 || edge.size() > 3)
            fail(edge, "an edge is [a, b] or [a, b, oneway]");
        bool oneway = false;
        if (edge.size() == 3)
        {
            if (!edge[2].IsScalar() || edge[2].Scalar() != "oneway")
                fail(edge[2], "the third element of an edge can only be 'oneway'");
            oneway = true;
        }
        int a = idOf(edge[0]);
        int b = idOf(edge[1]);
        if (a == b)
            fail(edge, "an edge cannot loop on a single node");
        Etape::get(a)->addVoisin(b, !oneway);
    }
};

} // namespace

LoadedGraph loadGraphString(const std::string& yaml,
                            StrategieV3& strat,
                            const ActionRegistry& registry,
                            const std::string& source_name)
{
    YAML::Node root;
    try
    {
        root = YAML::Load(yaml);
    }
    catch (const YAML::Exception& e)
    {
        throw GraphLoadError(source_name + ":" + std::to_string(e.mark.line + 1) + ":"
                             + std::to_string(e.mark.column + 1) + ": " + e.msg);
    }
    return Loader(source_name, strat, registry).load(root);
}

LoadedGraph loadGraphFile(const std::string& path,
                          StrategieV3& strat,
                          const ActionRegistry& registry)
{
    YAML::Node root;
    try
    {
        root = YAML::LoadFile(path);
    }
    catch (const YAML::BadFile&)
    {
        throw GraphLoadError(path + ": cannot open the file");
    }
    catch (const YAML::Exception& e)
    {
        throw GraphLoadError(path + ":" + std::to_string(e.mark.line + 1) + ":"
                             + std::to_string(e.mark.column + 1) + ": " + e.msg);
    }
    return Loader(path, strat, registry).load(root);
}

// ---------------------------------------------------------------------------------------------
// Dump
// ---------------------------------------------------------------------------------------------
namespace
{
std::string fmt(double v)
{
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.5f", v);
    std::string s(buf);
    if (s == "-0.00000")
        s = "0.00000";
    return s;
}

std::string fmtPose(const Pose& p)
{
    return "(" + fmt(static_cast<double>(p.getPosition().getX())) + ","
           + fmt(static_cast<double>(p.getPosition().getY())) + ","
           + fmt(static_cast<double>(p.getAngle())) + ")";
}

std::string fmtPairList(const std::vector<std::pair<int, int>>& l)
{
    std::string s = "[";
    for (size_t i = 0; i < l.size(); i++)
    {
        if (i > 0)
            s += ",";
        s += "(" + std::to_string(l[i].first) + "," + std::to_string(l[i].second) + ")";
    }
    return s + "]";
}

std::string fmtList(const std::vector<int>& l)
{
    std::string s = "[";
    for (size_t i = 0; i < l.size(); i++)
        s += (i ? "," : "") + std::to_string(l[i]);
    return s + "]";
}
} // namespace

void dumpGraph(std::ostream& os)
{
    auto& table = Etape::getTableauEtapesTotal();
    int total = Etape::getTotalEtapes();
    for (int i = 0; i < total && i < static_cast<int>(table.size()); i++)
    {
        Etape* e = table[i];
        if (!e)
            continue;
        char type[8];
        std::snprintf(type, sizeof(type), "0x%02x", static_cast<int>(e->getEtapeType()));
        os << "#" << i << " type=" << type << " name=\"" << e->getCustomName() << "\""
           << " pos=(" << fmt(static_cast<double>(e->getPosition().getX())) << ","
           << fmt(static_cast<double>(e->getPosition().getY())) << ")";
        if (e->getAction())
        {
            os << " goal=" << fmtPose(e->getAction()->getGoalPose())
               << " area=" << fmtPose(e->getAction()->getAreaCenter());
        }
        std::vector<int> children;
        for (int c = 0; c < e->getNbChildren(); c++)
            children.push_back(e->getChild(c)->getNumero());
        os << " active=" << (e->est_desactive() ? 0 : 1)
           << " boost=" << fmt(e->getBoostManuelDeScore())
           << " fin=" << e->getNumeroEtapeFinAction()
           << " linked=" << fmtList(e->getEtapesLieesParFinirEtape())
           << " linked_liaison=" << fmtPairList(e->getLiaisonsARetirerApresFinirEtape())
           << " activate_after=" << fmtList(e->getEtapeActiveApres())
           << " children=" << fmtList(children) << "\n";
    }
}

} // namespace krabi_graph
