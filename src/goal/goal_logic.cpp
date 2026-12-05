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

} // namespace goal_logic
