#include "goal_strategy/goal_logic.h"

#include <cmath>

namespace goal_logic
{

bool isWithinReach(const Position& cur, const Position& target, Distance reach)
{
    return (cur - target).getNorme() < reach;
}

bool isAlignedWithAngle(Angle target, Angle baseAngle, bool reverseGear, Angle reachAng)
{
    // When the active tool is on the back of the robot, the heading we want to
    // align is the robot heading turned by 180 degrees.
    Angle toolAngle = baseAngle;
    if (reverseGear)
    {
        toolAngle = toolAngle + Angle(M_PI);
    }

    Angle angular_error = AngleTools::diffAngle(target, toolAngle);
    return std::abs(static_cast<double>(angular_error)) < static_cast<double>(reachAng);
}

Position straightLineTarget(const Position& cur, Angle heading, Distance dist, bool sensRecule)
{
    const double angle = heading;                // Angle -> double
    const double sign = sensRecule ? -1.0 : 1.0; // recule subtracts, avance adds

    Position result = cur;
    result.setX(Distance(cur.getX() + dist * sign * std::cos(angle)));
    result.setY(Distance(cur.getY() + dist * sign * std::sin(angle)));
    return result;
}

float maxSpeedAtArrival(Etape::EtapeType type)
{
    // No need for a complete stop at intermediate pass-through points.
    return (type == Etape::EtapeType::POINT_PASSAGE) ? 0.1f : 0.f;
}

bool isParkedAt(const Position& cur, const std::vector<Position>& spots, Distance radius)
{
    for (const auto& spot : spots)
    {
        if ((cur - spot).getNorme() < radius)
        {
            return true;
        }
    }
    return false;
}

WallContact wallContact(Wall wall, bool reverse, double offset)
{
    const bool x_axis = wall == Wall::X_MIN || wall == Wall::X_MAX;
    // +1 for the walls at the negative side (X_MIN, Y_MIN): the table is on their positive side
    const double sign = (wall == Wall::X_MIN || wall == Wall::Y_MIN) ? 1. : -1.;
    // Heading that points from the wall to the inside of the table
    const double inward = x_axis ? (sign > 0 ? 0. : M_PI) : sign * M_PI / 2;
    // Back to the wall: facing the inside of the table. Front to the wall: facing the wall.
    const Angle heading = AngleTools::wrapAngle(Angle(reverse ? inward : inward + M_PI));
    // The wall is at +-1.5 (x) or +-1 (y); base_link stays @p offset inside the table
    const double coordinate = -sign * (x_axis ? 1.5 : 1.) + sign * offset;
    return { heading, coordinate, x_axis };
}

std::pair<Wall, Wall> recalageWalls(bool is_blue)
{
    return is_blue ? std::make_pair(Wall::X_MIN, Wall::Y_MIN)
                   : std::make_pair(Wall::Y_MIN, Wall::X_MAX);
}

ContactDetector::ContactDetector(const Position& start,
                                 double time,
                                 double min_travel,
                                 double still_dist,
                                 double still_time,
                                 double max_travel)
  : m_start(start)
  , m_reference(start)
  , m_reference_time(time)
  , m_min_travel(min_travel)
  , m_still_dist(still_dist)
  , m_still_time(still_time)
  , m_max_travel(max_travel)
{
}

bool ContactDetector::update(const Position& position, double time)
{
    m_travel = (position - m_start).getNorme();
    m_has_moved = m_has_moved || m_travel >= m_min_travel;
    if (m_max_travel > 0. && m_travel >= m_max_travel)
    {
        m_bound_reached = true;
        return true;
    }
    if ((position - m_reference).getNorme() > m_still_dist)
    {
        // Still moving: the stillness is measured from here
        m_reference = position;
        m_reference_time = time;
        return false;
    }
    return m_has_moved && (time - m_reference_time) >= m_still_time;
}

CorrectionCheck checkCorrection(double measured,
                                double coordinate,
                                Angle expected_heading,
                                Angle current_heading,
                                double max_distance,
                                double max_angle,
                                double* distance_error,
                                double* angle_error)
{
    const double l_distance = std::abs(measured - coordinate);
    const double l_angle
      = std::abs(static_cast<double>(AngleTools::diffAngle(expected_heading, current_heading)));
    if (distance_error)
    {
        *distance_error = l_distance;
    }
    if (angle_error)
    {
        *angle_error = l_angle;
    }
    if (l_distance > max_distance)
    {
        return CorrectionCheck::TOO_FAR;
    }
    return l_angle > max_angle ? CorrectionCheck::TOO_ROTATED : CorrectionCheck::OK;
}

} // namespace goal_logic
