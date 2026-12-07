/**
 * Recalage sur bordures, before the match.
 *
 * Pressed against a wall, the robot knows its heading (perpendicular to the wall) and ONE
 * coordinate (the wall +- the distance from the wheel axis to the face that touches it). The
 * service correct_pose (map_odom_publisher) then corrects map -> odom, the other coordinate is
 * kept. Two perpendicular walls give x, y and the heading.
 *
 * It is optional: it only runs when the service start_recalage is called, in WAIT_TIRETTE_IN or
 * WAIT_TIRETTE. Like the other movements of GoalStrat, it blocks loop(). The answers of
 * correct_pose arrive in m_recalage_cb_group, handled by another thread of the
 * MultiThreadedExecutor while loop() waits.
 */

#include "goal_strategy/goal.h"
#include "goal_strategy/goal_logic.h"

#include <chrono>
#include <cmath>
#include <unistd.h>

namespace
{
constexpr double CONTACT_OFFSET_BACK = 0.104;   // m, wheel axis -> back face (measured)
constexpr double CONTACT_OFFSET_FRONT = 0.1195; // m, wheel axis -> front face (not re-measured)
constexpr double CLEARANCE = 0.10;              // m, distance to move away from a wall
constexpr double MIN_PUSH_DIST = 0.02;          // m, travel needed before a stop means "contact"
constexpr double STILL_DIST = 0.002;            // m, max displacement to be "still"
constexpr double STILL_TIME = 0.3;              // s, still for this long = contact
constexpr double SETTLE_TIME = 0.2;             // s, keep pushing after the contact
constexpr double PUSH_TIMEOUT = 5.;             // s
constexpr double ALIGN_TIMEOUT = 5.;            // s
constexpr double SERVICE_TIMEOUT = 1.;          // s, wait for correct_pose
constexpr double MAX_CORRECTION_DIST = 0.15;    // m, a bigger correction is refused
constexpr double MAX_CORRECTION_ANGLE = 20. * M_PI / 180.; // rad, idem for the heading
} // namespace

/**
 * @brief Parameters, services and clients of the recalage. Called from the constructor.
 */
void GoalStrat::initRecalage()
{
    // With the lidar localisation, AMCL publishes map -> odom: the recalage is refused
    m_use_lidar_loc = this->declare_parameter("recalage.use_lidar_loc", false);
    // Where the robot is put for the match, and where the recalage brings it back
    m_start_x = this->declare_parameter("start_pose.x", -1.25);
    m_start_y = this->declare_parameter("start_pose.y", -0.75);
    m_start_theta = this->declare_parameter("start_pose.theta", M_PI / 2);
    // Simulation only: the simulated odometry (driven wheels) keeps counting while the robot slips
    // against the wall, so it never gets still. With a margin > 0, the push also ends when the
    // robot has travelled the distance to the wall plus this margin; the correction then removes
    // the slip. 0 = off (real robot: a wall that is not there must make the recalage fail).
    this->declare_parameter("recalage.slip_margin", 0.0);

    m_recalage_cb_group
      = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    m_correct_pose_client = this->create_client<krabi_msgs::srv::CorrectPose>(
      "correct_pose", rclcpp::ServicesQoS(), m_recalage_cb_group);
    m_start_recalage_srv = this->create_service<std_srvs::srv::Trigger>(
      "start_recalage",
      std::bind(&GoalStrat::startRecalageCallback, this, std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(),
      m_recalage_cb_group);
}

/**
 * @brief Request a recalage. It only sets a flag: the recalage runs in loop().
 */
void GoalStrat::startRecalageCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    const State l_state = m_state;
    response->success = false;
    if (l_state == State::INIT)
    {
        response->message = "refused: initialisation in progress";
    }
    else if (matchStarted() || (l_state != State::WAIT_TIRETTE_IN && l_state != State::WAIT_TIRETTE))
    {
        response->message = "refused: only before the match";
    }
    else if (m_recalage_busy || m_recalage_requested)
    {
        response->message = "refused: a recalage is already in progress";
    }
    else if (m_use_lidar_loc)
    {
        response->message = "refused: disabled with use_lidar_loc (AMCL publishes map->odom)";
    }
    else
    {
        m_recalage_requested = true;
        response->success = true;
        response->message = "accepted";
    }
    RCLCPP_INFO(this->get_logger(), "start_recalage: %s", response->message.c_str());
}

/**
 * @brief Run the requested recalage, if any. Called from loop().
 * @return true if a recalage was run (loop() has nothing else to do this time)
 */
bool GoalStrat::handleRecalageRequest()
{
    if (!m_recalage_requested)
    {
        return false;
    }
    // Busy before clearing the request: the service must not accept a second one in between
    m_recalage_busy = true;
    m_recalage_requested = false;
    if (!matchStarted())
    {
        recalageSequence();
    }
    m_recalage_busy = false;
    return true;
}

/**
 * @brief The sequence: the two walls of the start corner, then back to the start pose.
 * The robot is left holding its position.
 */
bool GoalStrat::recalageSequence()
{
    {
        std::lock_guard<std::mutex> l_lock(m_recalage_mutex);
        m_recalage_error.clear();
    }
    m_recalage_failed = false;
    RCLCPP_INFO(this->get_logger(), "Recalage bordure (%s)", m_is_blue ? "blue" : "yellow");

    // First order: Core only moves the robot once goal_strat has ordered something
    updateCurrentPose();
    holdPosition();
    m_strat_mvnt.max_speed.linear.x = 0.5f;
    m_strat_mvnt.max_speed_at_arrival = 0.f;

    // The order of the walls limits the rotations: the two starts do not have the same heading
    const auto [l_first_wall, l_second_wall] = goal_logic::recalageWalls(m_is_blue);
    const Position l_start{ Distance(m_start_x), Distance(m_start_y) };
    const double l_distance_to_start = (m_current_pose.getPosition() - l_start).getNorme();

    const bool l_ok = recalageSurBordure(l_first_wall, CLEARANCE)
                      && recalageSurBordure(l_second_wall, CLEARANCE)
                      && goToPosition(l_start,
                                      krabi_msgs::msg::StratMovement::FORWARD_OR_REVERSE,
                                      10. + 10. * l_distance_to_start)
                      && alignInPlace(Angle(m_start_theta));
    holdPosition();

    updateCurrentPose();
    if (l_ok)
    {
        RCLCPP_INFO_STREAM(this->get_logger(), "Recalage done, pose: " << m_current_pose);
    }
    else if (!matchStarted())
    {
        std::lock_guard<std::mutex> l_lock(m_recalage_mutex);
        if (m_recalage_error.empty())
        {
            m_recalage_error = "unknown cause";
        }
        m_recalage_failed = true; // reported by produce_diagnostics
    }
    return l_ok;
}

/**
 * @brief Recalage on one wall: align, push until contact, correct the pose, move away.
 * @param a_reverse true: the back touches the wall, false: the front
 */
bool GoalStrat::recalageSurBordure(goal_logic::Wall a_wall, double a_clearance, bool a_reverse)
{
    const auto l_contact = goal_logic::wallContact(
      a_wall, a_reverse, a_reverse ? CONTACT_OFFSET_BACK : CONTACT_OFFSET_FRONT);
    RCLCPP_INFO(this->get_logger(), "Recalage on a wall (%s)", l_contact.x_axis ? "x" : "y");

    // 1. Perpendicular to the wall
    if (!alignInPlace(l_contact.heading))
    {
        return false;
    }

    // 2. Push (fixed PWM with a current limit on the robot, small speed in simulation) until the
    // contact, then keep pushing a little so that the robot is flat against the wall
    updateCurrentPose();
    const double l_distance_to_wall
      = std::abs((l_contact.x_axis ? static_cast<double>(m_current_pose.getPosition().getX())
                                   : static_cast<double>(m_current_pose.getPosition().getY()))
                 - l_contact.coordinate);
    if (!pushUntilContact(a_reverse, l_distance_to_wall) || !sleepUnlessMatch(SETTLE_TIME))
    {
        return false;
    }

    // 3. Stop pushing BEFORE the correction: the odometry would keep moving otherwise
    holdPosition();
    m_strat_mvnt.orient = krabi_msgs::msg::StratMovement::STOP_ANGULAR;
    if (!sleepUnlessMatch(0.3)) // Core runs at 10 Hz
    {
        return false;
    }

    // 4. Sanity check: a big correction means the wrong wall, an object on the way, or a robot
    // that was not where it was believed to be
    updateCurrentPose();
    const double l_measured = l_contact.x_axis ? static_cast<double>(m_current_pose.getPosition().getX())
                                               : static_cast<double>(m_current_pose.getPosition().getY());
    double l_distance_error = 0.;
    double l_angle_error = 0.;
    const auto l_check = goal_logic::checkCorrection(l_measured,
                                                     l_contact.coordinate,
                                                     l_contact.heading,
                                                     m_current_pose.getAngle(),
                                                     MAX_CORRECTION_DIST,
                                                     MAX_CORRECTION_ANGLE,
                                                     &l_distance_error,
                                                     &l_angle_error);
    if (l_check != goal_logic::CorrectionCheck::OK)
    {
        char l_reason[96];
        snprintf(l_reason,
                 sizeof(l_reason),
                 "correction refused, too big (%.0f mm, %.0f deg)",
                 l_distance_error * 1000.,
                 l_angle_error * 180. / M_PI);
        return recalageFail(l_reason);
    }

    // 5. Correct map -> odom: the heading and the coordinate of the wall
    if (!correctPose(l_contact.coordinate, l_contact.x_axis, l_contact.heading))
    {
        return false;
    }

    // 6. Move away from the wall, without turning (the next step needs room to rotate)
    const Position l_target = goal_logic::straightLineTarget(m_current_pose.getPosition(),
                                                             m_current_pose.getAngle(),
                                                             Distance(a_clearance),
                                                             !a_reverse /* sensRecule */);
    return goToPosition(l_target,
                        a_reverse ? krabi_msgs::msg::StratMovement::FORWARD
                                  : krabi_msgs::msg::StratMovement::REVERSE,
                        3. + 10. * a_clearance);
}

/**
 * @brief Push against the wall (RECALAGE_BORDURE mode of Core) until the robot stops moving.
 * Contact = the position is still for STILL_TIME, after at least MIN_PUSH_DIST of travel (a robot
 * that does not start is still, without being at the wall).
 * In simulation (recalage.slip_margin > 0) the push also ends once the robot has travelled
 * a_distance_to_wall + the margin.
 */
bool GoalStrat::pushUntilContact(bool a_reverse, double a_distance_to_wall)
{
    recalage_bordure();
    override_gear = a_reverse ? krabi_msgs::msg::StratMovement::REVERSE
                              : krabi_msgs::msg::StratMovement::FORWARD;

    updateCurrentPose();
    const double l_slip_margin = this->get_parameter("recalage.slip_margin").as_double();
    goal_logic::ContactDetector l_detector(m_current_pose.getPosition(),
                                           this->now().seconds(),
                                           MIN_PUSH_DIST,
                                           STILL_DIST,
                                           STILL_TIME,
                                           l_slip_margin > 0. ? a_distance_to_wall + l_slip_margin
                                                              : 0.);
    const auto l_deadline = this->now() + rclcpp::Duration::from_seconds(PUSH_TIMEOUT);

    while (this->now() < l_deadline && !matchStarted())
    {
        publishStratMovement();
        usleep(50000);
        updateCurrentPose();
        if (!m_transform_found)
        {
            return recalageFail("odometry lost (no transform)");
        }
        if (l_detector.update(m_current_pose.getPosition(), this->now().seconds()))
        {
            RCLCPP_INFO(this->get_logger(),
                        l_detector.endedByTravelBound()
                          ? "Recalage: contact (travel bound: the odometry slips, after %.0f mm of "
                            "travel, the wall was %.0f mm away)"
                          : "Recalage: contact (robot still, after %.0f mm of travel)",
                        l_detector.travel() * 1000.,
                        a_distance_to_wall * 1000.);
            return true;
        }
    }
    return recalageFail(l_detector.hasMoved() ? "no contact with the wall"
                                    : "the robot did not move while pushing (already against the "
                                      "wall? wheels blocked? motors not enabled?)");
}

/**
 * @brief Turn in place until the heading is a_angle (absolute, in map)
 */
bool GoalStrat::alignInPlace(Angle a_angle)
{
    updateCurrentPose();
    override_gear = krabi_msgs::msg::StratMovement::FORWARD_OR_REVERSE;
    startAngular();
    const Position l_here = m_current_pose.getPosition();
    alignWithAngle(a_angle, l_here);

    const auto l_deadline = this->now() + rclcpp::Duration::from_seconds(ALIGN_TIMEOUT);
    while (this->now() < l_deadline && !matchStarted())
    {
        updateCurrentPose();
        if (isAlignedWithAngle(a_angle))
        {
            return true;
        }
        alignWithAngle(a_angle, l_here);
        usleep(50000);
    }
    return recalageFail("rotation impossible (robot blocked?)");
}

/**
 * @brief Go to a_target in a straight line
 * @param a_gear FORWARD, REVERSE or FORWARD_OR_REVERSE
 */
bool GoalStrat::goToPosition(Position a_target, int a_gear, double a_timeout)
{
    updateCurrentPose();
    m_goal_pose.setPosition(a_target);
    m_goal_pose.setAngle(m_current_pose.getAngle());
    override_gear = a_gear;
    startAngular();
    m_strat_mvnt.max_speed_at_arrival = 0.f;

    const auto l_deadline = this->now() + rclcpp::Duration::from_seconds(a_timeout);
    while (this->now() < l_deadline && !matchStarted())
    {
        publishStratMovement();
        usleep(50000);
        updateCurrentPose();
        if (goal_logic::isWithinReach(m_current_pose.getPosition(), a_target, Distance(REACH_DIST)))
        {
            override_gear = krabi_msgs::msg::StratMovement::FORWARD_OR_REVERSE;
            return true;
        }
    }
    override_gear = krabi_msgs::msg::StratMovement::FORWARD_OR_REVERSE;
    char l_reason[96];
    snprintf(l_reason,
             sizeof(l_reason),
             "position (%.2f, %.2f) not reached (obstacle?)",
             static_cast<double>(a_target.getX()),
             static_cast<double>(a_target.getY()));
    return recalageFail(l_reason);
}

/**
 * @brief Correct the pose of the robot in map (map -> odom): the heading, and one coordinate
 * @param a_coordinate x if a_x_axis, y otherwise
 */
bool GoalStrat::correctPose(double a_coordinate, bool a_x_axis, Angle a_heading)
{
    auto l_request = std::make_shared<krabi_msgs::srv::CorrectPose::Request>();
    l_request->x = static_cast<float>(a_coordinate); // ignored if set_x is false
    l_request->y = static_cast<float>(a_coordinate);
    l_request->theta = static_cast<float>(static_cast<double>(a_heading));
    l_request->set_x = a_x_axis;
    l_request->set_y = !a_x_axis;
    l_request->set_theta = true;

    const auto l_timeout = std::chrono::duration<double>(SERVICE_TIMEOUT);
    if (!m_correct_pose_client->wait_for_service(l_timeout))
    {
        return recalageFail("service correct_pose not available (map_odom_publisher)");
    }
    // No spin_until_future_complete: we are in a callback, the executor handles the answer
    auto l_future = m_correct_pose_client->async_send_request(l_request);
    if (l_future.wait_for(l_timeout) != std::future_status::ready)
    {
        m_correct_pose_client->remove_pending_request(l_future);
        return recalageFail("no answer from correct_pose");
    }
    const auto l_response = l_future.get();
    if (!l_response->success)
    {
        return recalageFail("correct_pose failed: " + l_response->message);
    }

    // The pose jumped: the goal of the hold is now elsewhere (up to the size of the correction,
    // beyond the wall in simulation) and Core would push towards it while the new map -> odom
    // reaches the TF buffer. Hold the corrected pose straight away: the same position, but for
    // the corrected coordinate
    Position l_hold = m_goal_pose.getPosition();
    if (a_x_axis)
    {
        l_hold.setX(Distance(a_coordinate));
    }
    else
    {
        l_hold.setY(Distance(a_coordinate));
    }
    m_goal_pose.setPosition(l_hold);
    m_goal_pose.setAngle(a_heading);
    publishStratMovement();

    usleep(100000); // the new map -> odom has to reach the TF buffer
    updateCurrentPose();
    holdPosition();
    return true;
}

/**
 * @brief Order the robot to stay where it is, free to choose its gear
 */
void GoalStrat::holdPosition()
{
    updateCurrentPose();
    m_goal_pose = m_current_pose;
    override_gear = krabi_msgs::msg::StratMovement::FORWARD_OR_REVERSE;
    startAngular();
    publishStratMovement();
}

/**
 * @brief Wait while repeating the current order
 * @return false if the match started meanwhile
 */
bool GoalStrat::sleepUnlessMatch(double a_seconds)
{
    const auto l_end
      = std::chrono::steady_clock::now() + std::chrono::duration<double>(a_seconds);
    while (std::chrono::steady_clock::now() < l_end && !matchStarted())
    {
        publishStratMovement();
        usleep(50000);
    }
    return !matchStarted();
}

/**
 * @brief Keep the first cause of failure (it is the real one)
 * @return false, so that one can write: return recalageFail("...");
 */
bool GoalStrat::recalageFail(const std::string& a_reason)
{
    if (matchStarted())
    {
        RCLCPP_INFO(this->get_logger(), "Recalage interrupted: the match starts");
        return false;
    }
    RCLCPP_ERROR(this->get_logger(), "Recalage: %s", a_reason.c_str());
    std::lock_guard<std::mutex> l_lock(m_recalage_mutex);
    if (m_recalage_error.empty())
    {
        m_recalage_error = a_reason;
    }
    return false;
}
