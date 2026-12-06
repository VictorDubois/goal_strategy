#pragma once

/**
 * Pure, ROS-free geometry/logic helpers extracted from GoalStrat (main.cpp).
 *
 * Everything here takes plain inputs and returns plain outputs: no rclcpp node,
 * no TF lookups, no member state, and crucially NO year #ifdef. That makes these
 * functions unit-testable in isolation, and the assertions about them stay valid
 * year after year (see test/test_goal_logic.cpp).
 *
 * Year-specific values (reach distances per actuator, park-spot coordinates,
 * the 2024 direction flip, ...) are deliberately kept OUT of these functions and
 * passed in as parameters, or left in the GoalStrat node wrappers that call them.
 */

#include <utility>
#include <vector>

#include "krabilib/angle.h"
#include "krabilib/distance.h"
#include "krabilib/position.h"
#include "krabilib/strategie/etape.h"

namespace goal_logic
{

/**
 * @brief Has the robot reached @p target ?
 * @param cur    current robot position
 * @param target position to reach
 * @param reach  arrival threshold (caller decides the value; may be year-specific)
 * @return true when the centre-to-centre distance is strictly below @p reach
 */
bool isWithinReach(const Position& cur, const Position& target, Distance reach);

/**
 * @brief Is the robot's tool aligned with @p target angle ?
 * @param target      desired absolute angle
 * @param baseAngle   current robot heading (before any reverse-gear correction)
 * @param reverseGear true when the active tool is on the back of the robot: the
 *                    effective tool angle is then @p baseAngle + pi
 * @param reachAng    angular tolerance
 * @return true when the wrapped angular error is strictly below @p reachAng
 */
bool isAlignedWithAngle(Angle target, Angle baseAngle, bool reverseGear, Angle reachAng);

/**
 * @brief Point @p dist away from @p cur along @p heading, used for straight moves.
 * @param sensRecule true to move backward (subtract), false to move forward (add)
 * @return the target position; its distance to @p cur is exactly @p dist
 */
Position straightLineTarget(const Position& cur, Angle heading, Distance dist, bool sensRecule);

/**
 * @brief Max speed allowed at arrival for the given step type.
 * @return 0.1 for a pass-through point (no need to stop), 0 otherwise (brake).
 */
float maxSpeedAtArrival(Etape::EtapeType type);

/**
 * @brief Is the robot within @p radius of any of the valid parking @p spots ?
 * @param spots valid end locations (caller supplies the year-specific coordinates)
 */
bool isParkedAt(const Position& cur, const std::vector<Position>& spots, Distance radius);

/// Table borders, in the map frame (origin at the centre of the table, 3 m x 2 m)
enum class Wall
{
    X_MIN, // x = -1.5
    X_MAX, // x = +1.5
    Y_MIN, // y = -1.0
    Y_MAX  // y = +1.0
};

/// What the robot knows once pressed against a wall
struct WallContact
{
    Angle heading;     ///< base_link heading in map: perpendicular to the wall
    double coordinate; ///< base_link x (X_MIN/X_MAX) or y (Y_MIN/Y_MAX) in map
    bool x_axis;       ///< true if @p coordinate is x
};

/**
 * @brief Pose of the robot when it touches @p wall.
 * @param reverse true: the back of the robot touches the wall, false: the front
 * @param offset  distance from the wheel axis centre to the face that touches the wall
 */
WallContact wallContact(Wall wall, bool reverse, double offset);

/**
 * @brief The two walls of the recalage, in the order they are visited.
 * The order limits the rotations: the two starting areas do not have the same heading.
 * Blue: X_MIN then Y_MIN. Yellow: Y_MIN then X_MAX.
 */
std::pair<Wall, Wall> recalageWalls(bool is_blue);

/**
 * @brief Detects that the robot, pushing against a wall, has stopped.
 *
 * Contact = the position did not change (less than @p still_dist) for @p still_time, after at
 * least @p min_travel of travel since the start of the push. Without the minimum travel, a robot
 * that does not start (motors off, wheels blocked) would look like a robot against the wall.
 *
 * Optional second exit, for the simulation: the contact is also declared when the robot has
 * travelled @p max_travel (the distance to the wall plus a margin). The simulated odometry is
 * the one of the driven wheels, which keep slipping against the wall: it never gets still.
 * Off by default (max_travel = 0), and always off on the real robot: a wall that is not there
 * must fail, not succeed.
 * Plain doubles for the time, so that it is testable without ROS.
 */
class ContactDetector
{
public:
    ContactDetector(const Position& start,
                    double time,
                    double min_travel,
                    double still_dist,
                    double still_time,
                    double max_travel = 0.);

    /// @return true as soon as the contact is detected
    bool update(const Position& position, double time);

    /// Has the robot travelled at least @p min_travel since the start ?
    bool hasMoved() const
    {
        return m_has_moved;
    }

    /// Was the contact declared because of max_travel (and not because the robot was still) ?
    bool endedByTravelBound() const
    {
        return m_bound_reached;
    }

    /// Distance travelled (straight line) since the start of the push
    double travel() const
    {
        return m_travel;
    }

private:
    Position m_start;
    Position m_reference; // where the robot was when it last moved
    double m_reference_time;
    double m_min_travel;
    double m_still_dist;
    double m_still_time;
    double m_max_travel;
    double m_travel = 0.;
    bool m_has_moved = false;
    bool m_bound_reached = false;
};

/// Result of the sanity check of a correction
enum class CorrectionCheck
{
    OK,
    TOO_FAR,    ///< the wall coordinate is too far from what the odometry says
    TOO_ROTATED ///< idem for the heading
};

/**
 * @brief Is the correction brought by a wall contact plausible ?
 * A big one means the wrong wall, an object on the way, or a robot that was not where it was
 * believed to be: the pose is then left as it is.
 * @param measured        x or y of the robot, according to the odometry
 * @param coordinate      x or y of the robot against the wall (wallContact().coordinate)
 * @param expected_heading heading against the wall (wallContact().heading)
 * @param current_heading  heading according to the odometry
 * @param distance_error   (out) |measured - coordinate|
 * @param angle_error      (out) |expected_heading - current_heading|, wrapped
 */
CorrectionCheck checkCorrection(double measured,
                                double coordinate,
                                Angle expected_heading,
                                Angle current_heading,
                                double max_distance,
                                double max_angle,
                                double* distance_error = nullptr,
                                double* angle_error = nullptr);

} // namespace goal_logic
