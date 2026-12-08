/**
 * Tests of the YAML graph loader (krabilib/strategie/graphLoader.h).
 *
 * - Evergreen unit tests: expressions, constants per color, nodes, edges, gating, errors.
 * - Golden tests: the graph of each migrated year, loaded from strategies/coupe20XX.yaml, is
 *   compared with a dump stored in test/golden/. For 2026 the golden was generated from the
 *   hand-written C++ graph before the migration, which proves the YAML is equivalent.
 *
 *   To regenerate the goldens after an intended change of a graph:
 *     KRABI_REGEN_GOLDEN=1 colcon test --packages-select goal_strategy --ctest-args -R
 * test_graph_loader then review the diff of test/golden/.
 *
 * Run with:  colcon test --packages-select goal_strategy
 */

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <regex>
#include <sstream>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "goal_strategy/coupe2026.h"
#include "goal_strategy/coupe2027.h"
#include "krabilib/strategie/carrierePierres.h"
#include "krabilib/strategie/constructionMur.h"
#include "krabilib/strategie/etape.h"
#include "krabilib/strategie/graphLoader.h"
#include "krabilib/strategie/strategiev3.h"

using krabi_graph::ActionRegistry;
using krabi_graph::Constants;
using krabi_graph::evalExpression;
using krabi_graph::GraphLoadError;
using krabi_graph::loadGraphString;

namespace
{

class TestStrategy : public StrategieV3
{
public:
    explicit TestStrategy(bool isYellow)
      : StrategieV3(isYellow, true)
    {
    }

protected:
    int getScoreEtape(int) override
    {
        return 0;
    }
};

ActionRegistry testRegistry()
{
    ActionRegistry r;
    r.add<CarrierePierres>("CARRIERE_PIERRES");
    r.add("EMPLACEMENT_MUR",
          [](const Pose& g, const Pose& a, const YAML::Node& p)
          {
              auto* mur = new EmplacementMur(g, a);
              mur->setPorte(p["porte"].as<bool>(false));
              return mur;
          });
    return r;
}

double X(Etape* e)
{
    return static_cast<double>(e->getPosition().getX());
}
double Y(Etape* e)
{
    return static_cast<double>(e->getPosition().getY());
}

std::vector<int> childrenOf(Etape* e)
{
    std::vector<int> c;
    for (int i = 0; i < e->getNbChildren(); i++)
        c.push_back(e->getChild(i)->getNumero());
    return c;
}

/** Expect loading to throw a GraphLoadError whose message contains `what` */
void expectLoadError(const std::string& yaml, const std::string& what)
{
    Etape::resetForTests();
    TestStrategy strat(false);
    ActionRegistry reg = testRegistry();
    try
    {
        loadGraphString(yaml, strat, reg, "test.yaml");
        FAIL() << "expected an error containing: " << what;
    }
    catch (const GraphLoadError& e)
    {
        EXPECT_NE(std::string(e.what()).find(what), std::string::npos)
          << "message was: " << e.what();
    }
}

} // namespace

// ------------------------------------------------------------------------------------------
// Expressions
// ------------------------------------------------------------------------------------------
TEST(GraphExpression, NumbersAndPrecedence)
{
    Constants c;
    EXPECT_DOUBLE_EQ(evalExpression("1.5", c), 1.5);
    EXPECT_DOUBLE_EQ(evalExpression(".5", c), 0.5);
    EXPECT_DOUBLE_EQ(evalExpression("1e-3", c), 0.001);
    EXPECT_DOUBLE_EQ(evalExpression("1 + 2 * 3", c), 7);
    EXPECT_DOUBLE_EQ(evalExpression("(1 + 2) * 3", c), 9);
    EXPECT_DOUBLE_EQ(evalExpression("8 / 4 / 2", c), 1);
    EXPECT_DOUBLE_EQ(evalExpression("1 - 2 - 3", c), -4);
    EXPECT_DOUBLE_EQ(evalExpression("-1.0 + 0.22", c), -0.78);
    EXPECT_DOUBLE_EQ(evalExpression("--2", c), 2);
    EXPECT_DOUBLE_EQ(evalExpression("2 * -3", c), -6);
    EXPECT_DOUBLE_EQ(evalExpression("-(1 + 1)", c), -2);
}

TEST(GraphExpression, ConstantsAndPi)
{
    Constants c{ { "reach", 0.22 }, { "offset_GD", M_PI } };
    EXPECT_DOUBLE_EQ(evalExpression("-1.0 + reach", c), -1.0 + 0.22);
    EXPECT_DOUBLE_EQ(evalExpression("pi", c), M_PI);
    EXPECT_DOUBLE_EQ(evalExpression("-pi / 2 + offset_GD", c), M_PI / 2);
}

TEST(GraphExpression, Errors)
{
    Constants c;
    EXPECT_THROW(evalExpression("", c), std::invalid_argument);
    EXPECT_THROW(evalExpression("1 +", c), std::invalid_argument);
    EXPECT_THROW(evalExpression("(1", c), std::invalid_argument);
    EXPECT_THROW(evalExpression("1 2", c), std::invalid_argument);
    EXPECT_THROW(evalExpression("reach", c), std::invalid_argument);
    EXPECT_THROW(evalExpression("1 / 0", c), std::invalid_argument);
    EXPECT_THROW(evalExpression("1 ^ 2", c), std::invalid_argument);
}

// ------------------------------------------------------------------------------------------
// Loader
// ------------------------------------------------------------------------------------------
class GraphLoaderTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        Etape::resetForTests();
    }
};

const char* SMALL_GRAPH = R"(
year: 2042
table: { image: none.png, width: 3.0, height: 2.0 }
constants:
  reach: 0.2
  side: { yellow: 1, blue: -1 }
  double_reach: 2 * reach
garage: base
nodes:
  - { id: base, type: DEPART, pos: [-1.2, 0.1] }
  - id: carriere
    type: CARRIERE_PIERRES
    goal: ["-1.0 + reach", -0.4, "pi / 2 * side"]
    area: [-1.0, -0.4, 0]
  - id: mur
    type: EMPLACEMENT_MUR
    name: the wall
    goal: [-0.5, "-0.75 + double_reach", 0]
    params: { porte: true }
    boost: 3
  - { id: pp, pos: [-0.7, -0.2], active: false, linked: [carriere], activate_after: mur }
  - { id: fin, pos: [-0.3, -0.2] }
  - { id: carriere_bis, type: CARRIERE_PIERRES, goal: [-0.2, 0.3, 0], fin_action: fin, linked: [carriere] }
edges:
  - [base, carriere]
  - [carriere, mur, oneway]
  - [pp, mur]
  - [pp, base]
editor:
  types: { CARRIERE_PIERRES: { color: "#996633" } }
)";

TEST_F(GraphLoaderTest, BuildsNodesInOrderWithBlueCoordinates)
{
    TestStrategy strat(/*isYellow=*/false);
    auto g = loadGraphString(SMALL_GRAPH, strat, testRegistry());

    ASSERT_EQ(Etape::getTotalEtapes(), 6);
    EXPECT_EQ(g.ids.at("base"), 0);
    EXPECT_EQ(g.ids.at("carriere"), 1);
    EXPECT_EQ(g.ids.at("carriere_bis"), 5);
    EXPECT_EQ(g.garage, 0);
    EXPECT_DOUBLE_EQ(g.constants.at("double_reach"), 0.4);

    Etape* base = Etape::get(0);
    EXPECT_EQ(base->getEtapeType(), Etape::DEPART);
    EXPECT_EQ(base->getCustomName(), "base");
    EXPECT_NEAR(X(base), -1.2, 1e-9);
    EXPECT_NEAR(Y(base), 0.1, 1e-9);

    // An action: the etape is at the goal, of the action's type
    Etape* carriere = Etape::get(1);
    EXPECT_EQ(carriere->getEtapeType(), Etape::CARRIERE_PIERRES);
    EXPECT_NEAR(X(carriere), -0.8, 1e-9);
    Pose goal = carriere->getAction()->getGoalPose();
    Pose area = carriere->getAction()->getAreaCenter();
    EXPECT_NEAR(static_cast<double>(goal.getAngle()), -M_PI / 2, 1e-9); // side = -1 for blue
    EXPECT_NEAR(static_cast<double>(area.getPosition().getX()), -1.0, 1e-9);

    // Without 'area', the area is the goal; params reach the factory; name and boost
    Etape* mur = Etape::get(2);
    EXPECT_EQ(mur->getCustomName(), "the wall");
    EXPECT_NEAR(Y(mur), -0.35, 1e-9);
    EXPECT_TRUE(static_cast<EmplacementMur*>(mur->getAction())->isPorte());
    EXPECT_NEAR(
      static_cast<double>(mur->getAction()->getAreaCenter().getPosition().getY()), -0.35, 1e-9);
    EXPECT_FLOAT_EQ(mur->getBoostManuelDeScore(), 3.f);

    // Default type, gating
    Etape* pp = Etape::get(3);
    EXPECT_EQ(pp->getEtapeType(), Etape::POINT_PASSAGE);
    EXPECT_TRUE(pp->est_desactive());
    EXPECT_EQ(pp->getEtapesLieesParFinirEtape(), std::vector<int>({ 1 }));
    EXPECT_EQ(pp->getEtapeActiveApres(), std::vector<int>({ 2 }));
    EXPECT_TRUE(mur->est_desactive()); // addEtapeActiveApres deactivates the target
    EXPECT_EQ(Etape::get(5)->getNumeroEtapeFinAction(), 4);
    EXPECT_EQ(Etape::get(4)->getNumeroEtapeFinAction(), 4); // default: itself

    // Edges, in file order; the oneway one is only carriere -> mur
    EXPECT_EQ(childrenOf(base), std::vector<int>({ 1, 3 }));
    EXPECT_EQ(childrenOf(carriere), std::vector<int>({ 0, 2 }));
    EXPECT_EQ(childrenOf(mur), std::vector<int>({ 3 }));
    EXPECT_EQ(childrenOf(pp), std::vector<int>({ 2, 0 }));
}

TEST_F(GraphLoaderTest, YellowMirrorsXAndUsesYellowConstants)
{
    TestStrategy strat(/*isYellow=*/true);
    loadGraphString(SMALL_GRAPH, strat, testRegistry());

    Etape* carriere = Etape::get(1);
    EXPECT_NEAR(X(carriere), 0.8, 1e-9); // positionC mirrors x for yellow
    EXPECT_NEAR(Y(carriere), -0.4, 1e-9);
    EXPECT_NEAR(static_cast<double>(carriere->getAction()->getGoalPose().getAngle()),
                M_PI / 2,
                1e-9); // side = 1 for yellow, angles are not mirrored
}

TEST_F(GraphLoaderTest, StrategieV3HelpersAndTableGrowth)
{
    // The table is not initialised: the loader must grow it
    TestStrategy strat(false);
    std::string path = std::string(::testing::TempDir()) + "graph_loader_test.yaml";
    {
        std::ofstream f(path);
        f << SMALL_GRAPH;
    }
    strat.loadGraph(path, testRegistry());
    EXPECT_EQ(strat.etapeIndex("pp"), 3);
    EXPECT_EQ(strat.etape("mur")->getCustomName(), "the wall");
    EXPECT_DOUBLE_EQ(strat.graphConstant("reach"), 0.2);
    EXPECT_THROW(strat.etape("nope"), std::out_of_range);
    EXPECT_THROW(strat.graphConstant("nope"), std::out_of_range);
}

TEST_F(GraphLoaderTest, ErrorsHaveFileAndLine)
{
    expectLoadError("garage: a\nnodes:\n  - { id: a, pos: [0, 1] }\n  - { id: a, pos: [0, 2] }\n",
                    "test.yaml:4:");
    expectLoadError("garage: a\nnodes:\n  - { id: a, pos: [0, 1] }\n  - { id: a, pos: [0, 2] }\n",
                    "duplicate id 'a'");
    expectLoadError("garage: a\nnodes:\n  - { id: a, pos: [0, 1] }\nedges:\n  - [a, b]\n",
                    "test.yaml:5:");
    expectLoadError("garage: a\nnodes:\n  - { id: a, pos: [0, 1] }\nedges:\n  - [a, b]\n",
                    "unknown node id 'b'");
    expectLoadError("garage: a\nnodes:\n  - { id: a, type: TRUC, pos: [0, 1] }\n",
                    "unknown type 'TRUC'");
    expectLoadError("garage: a\nnodes:\n  - { id: a, pos: [0, \"1 + reach\"] }\n",
                    "unknown constant 'reach'");
    expectLoadError("garage: a\nnodes:\n  - { id: a, pos: [0, 1], colour: red }\n",
                    "unknown key 'colour'");
    expectLoadError("nodes:\n  - { id: a, pos: [0, 1] }\n", "missing 'garage'");
    expectLoadError("garage: a\nnodes:\n  - { id: a, type: CARRIERE_PIERRES, pos: [0, 1] }\n",
                    "not a 'pos'");
    expectLoadError("garage: a\nnodes:\n  - { id: a, type: DEPART, goal: [0, 1, 0] }\n",
                    "not 'goal'");
    expectLoadError("garage: a\nnodes:\n  - { id: a, pos: [0, 1] }\n  - { id: b, pos: [0, 2] }\n"
                    "edges:\n  - [a, b, twoway]\n",
                    "can only be 'oneway'");
    expectLoadError(
      "garage: a\nconstants:\n  k: { yellow: 1 }\nnodes:\n  - { id: a, pos: [0, 1] }\n",
      "needs both 'yellow' and 'blue'");
    expectLoadError("garage: a\nnodes: [\n", "test.yaml:");
}

// ------------------------------------------------------------------------------------------
// Golden tests of the year graphs
// ------------------------------------------------------------------------------------------
namespace
{

/** Compare two dumps: text must be equal, numbers within 1e-4. A name "Undefined" in the
 * golden (unnamed node of the old C++) matches any name. */
void expectSameDump(const std::string& expected, const std::string& actual)
{
    std::istringstream e(expected), a(actual);
    std::string le, la;
    int line = 0;
    static const std::regex number(R"(-?\d+\.\d+)");
    static const std::regex name(R"(name="[^"]*")");
    while (true)
    {
        bool has_e = static_cast<bool>(std::getline(e, le));
        bool has_a = static_cast<bool>(std::getline(a, la));
        line++;
        if (!has_e || !has_a)
        {
            EXPECT_EQ(has_e, has_a) << "the dumps have a different number of lines";
            return;
        }
        if (le.find("name=\"Undefined\"") != std::string::npos)
            la = std::regex_replace(la, name, "name=\"Undefined\"");

        std::vector<double> ne, na;
        for (std::sregex_iterator it(le.begin(), le.end(), number), end; it != end; ++it)
            ne.push_back(std::stod(it->str()));
        for (std::sregex_iterator it(la.begin(), la.end(), number), end; it != end; ++it)
            na.push_back(std::stod(it->str()));
        bool same = std::regex_replace(le, number, "N") == std::regex_replace(la, number, "N")
                    && ne.size() == na.size();
        for (size_t i = 0; same && i < ne.size(); i++)
            same = std::fabs(ne[i] - na[i]) < 1e-4;
        EXPECT_TRUE(same) << "line " << line << "\n  golden: " << le << "\n  loaded: " << la;
    }
}

std::string goldenPath(const std::string& name)
{
    return std::string(GOLDEN_DIR) + "/" + name + ".txt";
}

/** Compare the current global graph with the golden, or write it if KRABI_REGEN_GOLDEN=1 */
void checkGolden(const std::string& name)
{
    std::ostringstream dump;
    krabi_graph::dumpGraph(dump);
    const char* regen = std::getenv("KRABI_REGEN_GOLDEN");
    if (regen && std::string(regen) == "1")
    {
        std::ofstream f(goldenPath(name));
        f << dump.str();
        GTEST_SKIP() << "golden regenerated: " << goldenPath(name);
    }
    std::ifstream f(goldenPath(name));
    ASSERT_TRUE(f.good()) << "missing golden " << goldenPath(name);
    std::stringstream golden;
    golden << f.rdbuf();
    expectSameDump(golden.str(), dump.str());
}

} // namespace

class YearGraphTest : public ::testing::TestWithParam<bool>
{
protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok())
            rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite()
    {
        if (rclcpp::ok())
            rclcpp::shutdown();
    }
    void SetUp() override
    {
        Etape::resetForTests();
        m_node = std::make_shared<rclcpp::Node>("test_graph_loader");
    }
    std::string color() const
    {
        return GetParam() ? "yellow" : "blue";
    }
    rclcpp::Node::SharedPtr m_node;
};

TEST_P(YearGraphTest, Coupe2026)
{
    Coupe2026 strat(GetParam(), m_node, std::string(STRATEGIES_DIR) + "/coupe2026.yaml");
    checkGolden("coupe2026_" + color());
}

// 2027 is being edited: no golden, only check that it loads and is consistent
TEST_P(YearGraphTest, Coupe2027Loads)
{
    Coupe2027 strat(GetParam(), m_node, std::string(STRATEGIES_DIR) + "/coupe2027.yaml");
    EXPECT_EQ(Etape::get(0)->getEtapeType(), Etape::DEPART) << "node 0 is the starting point";
    EXPECT_EQ(strat.getParkedPosition(), strat.etape("base")->getPosition());
}

INSTANTIATE_TEST_SUITE_P(Colors,
                         YearGraphTest,
                         ::testing::Values(true, false),
                         [](const auto& info) { return info.param ? "yellow" : "blue"; });
