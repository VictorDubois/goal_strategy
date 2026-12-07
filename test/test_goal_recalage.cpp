/**
 * The recalage bordure of GoalStrat, from the start_recalage service to the end of the sequence,
 * against a fake robot with walls (fake_robot.h): no Gazebo, no main_strat.
 *
 * The fake robot believes it is on its nominal start pose, but is really a few cm away: the
 * recalage has to find out by pushing against the walls. The tests check what it asks to
 * correct_pose, where the robot really ends, and why it fails when it does.
 *
 * Only ONE GoalStrat per test binary (Etape stores its graph in a process-global static), so the
 * node and the fake robot are shared by all the tests, which reset the robot and run one after
 * the other. The test that makes the match start (tirette) must stay the last one.
 *
 * Blue (the default of the isBlue parameter): X_MIN, then Y_MIN, then back to the start pose.
 * The yellow order is tested in test_goal_logic.cpp (recalageWalls).
 */

#include <chrono>
#include <memory>
#include <thread>

#include <unistd.h>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "fake_robot.h"
#include "goal_strategy/goal.h"

using namespace std::chrono_literals;
using Pose2D = FakeRobot::Pose2D;

namespace
{
// Where the robot is supposed to be at the beginning (default of start_pose.* in GoalStrat)
const Pose2D NOMINAL_START{ -1.25, -0.75, M_PI / 2 };
// The contact poses (CONTACT_OFFSET_BACK = 0.104 m, tables walls at +-1.5 and +-1)
constexpr double X_MIN_CONTACT = -1.5 + 0.104;
constexpr double Y_MIN_CONTACT = -1. + 0.104;
} // namespace

class GoalRecalageTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        node_ = std::make_shared<GoalStrat>();
        node_->initTF();
        robot_ = std::make_shared<FakeRobot>();
        client_node_ = std::make_shared<rclcpp::Node>("recalage_test_client");
        client_ = client_node_->create_client<std_srvs::srv::Trigger>("start_recalage");
        tirette_pub_ = client_node_->create_publisher<std_msgs::msg::Bool>("tirette", 5);

        executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
        executor_->add_node(node_);
        executor_->add_node(robot_);
        executor_->add_node(client_node_);
        spinner_ = std::thread([]() { executor_->spin(); });
        ASSERT_TRUE(client_->wait_for_service(5s));
    }

    static void TearDownTestSuite()
    {
        executor_->cancel();
        spinner_.join();
        executor_.reset();
        client_.reset();
        tirette_pub_.reset();
        client_node_.reset();
        robot_.reset();
        node_.reset();
    }

    void SetUp() override
    {
        // The previous recalage is over, the robot is put back where it believes to be
        ASSERT_TRUE(waitUntilIdle(5s));
        robot_->pushSpeed = 0.3;
        setSlipMargin(0.); // the real robot's setting
    }

    static void setSlipMargin(double a_margin)
    {
        node_->set_parameter(rclcpp::Parameter("recalage.slip_margin", a_margin));
    }

    static bool waitUntil(const std::function<bool()>& a_condition,
                          std::chrono::milliseconds a_timeout)
    {
        const auto l_deadline = std::chrono::steady_clock::now() + a_timeout;
        while (!a_condition() && std::chrono::steady_clock::now() < l_deadline)
        {
            std::this_thread::sleep_for(20ms);
        }
        return a_condition();
    }
    static bool waitUntilIdle(std::chrono::milliseconds a_timeout)
    {
        return waitUntil([]() { return !node_->isRecalageRunning(); }, a_timeout);
    }

    /// The robot really is at NOMINAL_START + a_error, and believes to be at NOMINAL_START
    static void putRobot(Pose2D a_error, bool a_walls = true, bool a_slip = false)
    {
        robot_->reset(NOMINAL_START, a_error, a_walls, a_slip);
        std::this_thread::sleep_for(300ms); // the TF has to reach goal_strat
    }

    static std_srvs::srv::Trigger::Response::SharedPtr requestRecalage()
    {
        auto l_future = client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        if (l_future.wait_for(3s) != std::future_status::ready)
        {
            return nullptr;
        }
        return l_future.get();
    }

    /// Request a recalage and wait for its end
    static void runRecalage(std::chrono::seconds a_timeout = 40s)
    {
        const auto l_answer = requestRecalage();
        ASSERT_NE(l_answer, nullptr);
        ASSERT_TRUE(l_answer->success) << l_answer->message;
        ASSERT_TRUE(waitUntilIdle(a_timeout)) << "the recalage does not end";
    }

    static diagnostic_msgs::msg::DiagnosticStatus diagnostics()
    {
        diagnostic_updater::DiagnosticStatusWrapper l_stat;
        node_->produce_diagnostics(l_stat);
        return l_stat; // (the wrapper cannot be copied, its base can)
    }

    static std::shared_ptr<GoalStrat> node_;
    static std::shared_ptr<FakeRobot> robot_;
    static std::shared_ptr<rclcpp::Node> client_node_;
    static rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
    static rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr tirette_pub_;
    static std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    static std::thread spinner_;
};

std::shared_ptr<GoalStrat> GoalRecalageTest::node_;
std::shared_ptr<FakeRobot> GoalRecalageTest::robot_;
std::shared_ptr<rclcpp::Node> GoalRecalageTest::client_node_;
rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr GoalRecalageTest::client_;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr GoalRecalageTest::tirette_pub_;
std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> GoalRecalageTest::executor_;
std::thread GoalRecalageTest::spinner_;

// ---------------------------------------------------------------------------

// The whole point: the robot is a few cm and a few degrees off, and ends up on its start pose
TEST_F(GoalRecalageTest, FindsItsRealPoseAgainstTheTwoWalls)
{
    putRobot({ 0.04, -0.03, 0.05 });
    runRecalage();

    EXPECT_FALSE(node_->hasRecalageFailed()) << node_->getRecalageError();
    EXPECT_EQ(node_->getRecalageError(), "");

    // Two corrections: x and heading against X_MIN, then y and heading against Y_MIN
    const auto l_corrections = robot_->corrections();
    ASSERT_EQ(l_corrections.size(), 2u);
    EXPECT_TRUE(l_corrections[0].set_x);
    EXPECT_FALSE(l_corrections[0].set_y);
    EXPECT_TRUE(l_corrections[0].set_theta);
    EXPECT_NEAR(l_corrections[0].x, X_MIN_CONTACT, 1e-3);
    EXPECT_NEAR(l_corrections[0].theta, 0., 1e-3);
    EXPECT_FALSE(l_corrections[1].set_x);
    EXPECT_TRUE(l_corrections[1].set_y);
    EXPECT_TRUE(l_corrections[1].set_theta);
    EXPECT_NEAR(l_corrections[1].y, Y_MIN_CONTACT, 1e-3);
    EXPECT_NEAR(l_corrections[1].theta, M_PI / 2, 1e-3);

    // The robot really is on its start pose (it was 5 cm off), and now knows it
    const Pose2D l_true = robot_->truePose();
    const Pose2D l_believed = robot_->believedPose();
    EXPECT_NEAR(l_true.x, NOMINAL_START.x, 0.03);
    EXPECT_NEAR(l_true.y, NOMINAL_START.y, 0.03);
    EXPECT_NEAR(FakeRobot::wrap(l_true.th - NOMINAL_START.th), 0., 0.05);
    EXPECT_NEAR(l_believed.x, l_true.x, 0.015);
    EXPECT_NEAR(l_believed.y, l_true.y, 0.015);
    EXPECT_NEAR(FakeRobot::wrap(l_believed.th - l_true.th), 0., 0.03);

    EXPECT_EQ(std::string(diagnostics().message).find("Recalage bordure failed"), std::string::npos);
}

TEST_F(GoalRecalageTest, ARobotThatIsAlreadyWellPlacedIsLeftWhereItIs)
{
    putRobot({ 0., 0., 0. });
    runRecalage();

    EXPECT_FALSE(node_->hasRecalageFailed()) << node_->getRecalageError();
    const Pose2D l_true = robot_->truePose();
    EXPECT_NEAR(l_true.x, NOMINAL_START.x, 0.03);
    EXPECT_NEAR(l_true.y, NOMINAL_START.y, 0.03);
}

// What the Gazebo simulation did with the driven wheels' odometry: the chassis is stopped by the
// wall but the odometry keeps advancing. "Odometry still" can never be seen: nothing is corrected
TEST_F(GoalRecalageTest, SlippingOdometryNeverSeesTheWall)
{
    putRobot({ 0.04, -0.03, 0. }, true, true /* slip */);
    runRecalage();

    EXPECT_TRUE(node_->hasRecalageFailed());
    EXPECT_NE(node_->getRecalageError().find("no contact with the wall"), std::string::npos)
      << node_->getRecalageError();
    EXPECT_TRUE(robot_->corrections().empty());

    const auto l_stat = diagnostics();
    EXPECT_EQ(l_stat.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    EXPECT_NE(std::string(l_stat.message).find("Recalage bordure failed"), std::string::npos)
      << l_stat.message;
}

// The simulation: same slipping odometry, but with recalage.slip_margin (launch file, simulation
// only) the push ends after the distance to the wall + the margin, and the correction removes it
TEST_F(GoalRecalageTest, InSimulationTheTravelBoundReplacesTheStillness)
{
    setSlipMargin(0.05);
    putRobot({ 0.04, -0.03, 0.05 }, true, true /* slip */);
    runRecalage();

    EXPECT_FALSE(node_->hasRecalageFailed()) << node_->getRecalageError();
    const auto l_corrections = robot_->corrections();
    ASSERT_EQ(l_corrections.size(), 2u);
    EXPECT_NEAR(l_corrections[0].x, X_MIN_CONTACT, 1e-3);
    EXPECT_NEAR(l_corrections[1].y, Y_MIN_CONTACT, 1e-3);

    const Pose2D l_true = robot_->truePose();
    const Pose2D l_believed = robot_->believedPose();
    EXPECT_NEAR(l_true.x, NOMINAL_START.x, 0.03);
    EXPECT_NEAR(l_true.y, NOMINAL_START.y, 0.03);
    EXPECT_NEAR(l_believed.x, l_true.x, 0.015);
    EXPECT_NEAR(l_believed.y, l_true.y, 0.015);
}

TEST_F(GoalRecalageTest, NoWallMeansNoContactAndNoCorrection)
{
    putRobot({ 0., 0., 0. }, false /* no wall */);
    runRecalage();

    EXPECT_TRUE(node_->hasRecalageFailed());
    EXPECT_NE(node_->getRecalageError().find("no contact with the wall"), std::string::npos)
      << node_->getRecalageError();
    EXPECT_TRUE(robot_->corrections().empty());
}

TEST_F(GoalRecalageTest, ARobotThatDoesNotMoveIsReportedAsSuch)
{
    putRobot({ 0., 0., 0. });
    robot_->pushSpeed = 0.; // motors off, wheels blocked...
    runRecalage();

    EXPECT_TRUE(node_->hasRecalageFailed());
    EXPECT_NE(node_->getRecalageError().find("did not move"), std::string::npos)
      << node_->getRecalageError();
    EXPECT_TRUE(robot_->corrections().empty());
}

// 25 cm off: not a recalage, the robot was not where it was believed to be. The pose is left alone
TEST_F(GoalRecalageTest, ATooBigCorrectionIsRefused)
{
    putRobot({ 0.25, 0., 0. });
    runRecalage();

    EXPECT_TRUE(node_->hasRecalageFailed());
    EXPECT_NE(node_->getRecalageError().find("too big"), std::string::npos)
      << node_->getRecalageError();
    EXPECT_TRUE(robot_->corrections().empty());
}

TEST_F(GoalRecalageTest, AFailureDoesNotPreventTheNextRecalage)
{
    putRobot({ 0., 0., 0. }, false /* no wall */);
    runRecalage();
    ASSERT_TRUE(node_->hasRecalageFailed());

    putRobot({ 0.02, 0.02, 0. }); // the walls are back
    runRecalage();
    EXPECT_FALSE(node_->hasRecalageFailed()) << node_->getRecalageError();
    EXPECT_EQ(robot_->corrections().size(), 2u);
}

// ---------------------------------------------------------------------------
// Keep last: the match starts
// ---------------------------------------------------------------------------

// The tirette is inserted then pulled while the robot pushes: stop at once, never push into a
// wall when the match starts. It is not a failure of the recalage.
TEST_F(GoalRecalageTest, TheMatchStartsDuringTheRecalage)
{
    putRobot({ 0., 0., 0. }, false /* the robot keeps pushing */);
    const auto l_answer = requestRecalage();
    ASSERT_NE(l_answer, nullptr);
    ASSERT_TRUE(l_answer->success) << l_answer->message;
    ASSERT_TRUE(waitUntil([]() { return robot_->truePose().x < NOMINAL_START.x - 0.05; }, 10s))
      << "the robot does not push";

    std_msgs::msg::Bool l_msg;
    l_msg.data = false; // inserted
    tirette_pub_->publish(l_msg);
    std::this_thread::sleep_for(200ms);
    l_msg.data = true; // pulled
    tirette_pub_->publish(l_msg);
    const auto l_pulled = std::chrono::steady_clock::now();

    ASSERT_TRUE(waitUntilIdle(4s)) << "the recalage goes on after the start of the match";
    EXPECT_LT(std::chrono::steady_clock::now() - l_pulled, 3s);
    EXPECT_FALSE(node_->hasRecalageFailed());
    EXPECT_TRUE(robot_->corrections().empty());

    // And no new recalage once the match started
    const auto l_refused = requestRecalage();
    ASSERT_NE(l_refused, nullptr);
    EXPECT_FALSE(l_refused->success);
    EXPECT_NE(l_refused->message.find("only before the match"), std::string::npos)
      << l_refused->message;
}

int main(int argc, char** argv)
{
    // The fake robot publishes /tf: its own ROS domain, so that it never reaches a robot or a
    // simulation running on the same network (domain 0 by default). 1..101 are valid domains.
    rclcpp::InitOptions l_init_options;
    l_init_options.set_domain_id(1 + static_cast<size_t>(getpid()) % 101);
    rclcpp::init(argc, argv, l_init_options);
    testing::InitGoogleTest(&argc, argv);
    int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
