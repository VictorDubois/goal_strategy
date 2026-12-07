/**
 * Tier 1 — EVERGREEN unit tests for the pure logic extracted from GoalStrat.
 *
 * These assert only year-agnostic invariants of geometry/maths (a closer point
 * is preferred, reverse gear flips the heading by pi, a straight move preserves
 * distance, ...). They name NO competition-specific coordinate or score, so they
 * must keep passing when the yearly rules change. Anything year-specific lives in
 * test_coupe20XX.cpp instead, guarded by the matching YEAR_20XX macro.
 *
 * Run with:  colcon test --packages-select goal_strategy
 */

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "goal_strategy/goal_logic.h"

using goal_logic::isAlignedWithAngle;
using goal_logic::isParkedAt;
using goal_logic::isWithinReach;
using goal_logic::maxSpeedAtArrival;
using goal_logic::straightLineTarget;
using goal_logic::Wall;
using goal_logic::wallContact;

namespace
{
Position pos(double x, double y)
{
    return Position(Distance(x), Distance(y));
}
const Angle TWO_DEG = AngleTools::deg2rad(AngleDeg(2));
} // namespace

// ---------------------------------------------------------------------------
// isWithinReach
// ---------------------------------------------------------------------------

TEST(IsWithinReach, TrueWhenCloserThanThreshold)
{
    EXPECT_TRUE(isWithinReach(pos(0, 0), pos(0.01, 0), Distance(0.02)));
}

TEST(IsWithinReach, FalseWhenFurtherThanThreshold)
{
    EXPECT_FALSE(isWithinReach(pos(0, 0), pos(0.05, 0), Distance(0.02)));
}

TEST(IsWithinReach, BoundaryIsExclusive)
{
    // distance == reach must NOT count as arrived (strict <)
    EXPECT_FALSE(isWithinReach(pos(0, 0), pos(0.02, 0), Distance(0.02)));
}

TEST(IsWithinReach, SymmetricInArguments)
{
    Position a = pos(1.0, -0.5);
    Position b = pos(1.3, -0.2);
    EXPECT_EQ(isWithinReach(a, b, Distance(0.5)), isWithinReach(b, a, Distance(0.5)));
}

// ---------------------------------------------------------------------------
// isAlignedWithAngle
// ---------------------------------------------------------------------------

TEST(IsAlignedWithAngle, AlignedAtZeroError)
{
    EXPECT_TRUE(isAlignedWithAngle(Angle(0), Angle(0), /*reverse=*/false, TWO_DEG));
}

TEST(IsAlignedWithAngle, ReverseGearFlipsHeadingByPi)
{
    // Facing 0, but tool is on the back: we are aligned with a target of pi.
    EXPECT_TRUE(isAlignedWithAngle(Angle(M_PI), Angle(0), /*reverse=*/true, TWO_DEG));
    // ... and NOT aligned with that same target in forward gear.
    EXPECT_FALSE(isAlignedWithAngle(Angle(M_PI), Angle(0), /*reverse=*/false, TWO_DEG));
}

TEST(IsAlignedWithAngle, HandlesWrapAroundNearPi)
{
    // 3.13 rad and -3.13 rad are only ~1.3 deg apart once wrapped → aligned.
    EXPECT_TRUE(isAlignedWithAngle(Angle(3.13), Angle(-3.13), /*reverse=*/false, TWO_DEG));
}

TEST(IsAlignedWithAngle, ToleranceBoundary)
{
    EXPECT_TRUE(isAlignedWithAngle(
      AngleTools::deg2rad(AngleDeg(1)), Angle(0), /*reverse=*/false, TWO_DEG));
    EXPECT_FALSE(isAlignedWithAngle(
      AngleTools::deg2rad(AngleDeg(3)), Angle(0), /*reverse=*/false, TWO_DEG));
}

// ---------------------------------------------------------------------------
// straightLineTarget
// ---------------------------------------------------------------------------

TEST(StraightLineTarget, PreservesDistance)
{
    Position cur = pos(1.0, 1.0);
    Position target = straightLineTarget(cur, Angle(0.7), Distance(0.5), /*recule=*/false);
    double moved = static_cast<double>((target - cur).getNorme());
    EXPECT_NEAR(moved, 0.5, 1e-9);
}

TEST(StraightLineTarget, ForwardAndReverseAreOpposite)
{
    Position cur = pos(2.0, -1.0);
    Angle heading(1.2);
    Position fwd = straightLineTarget(cur, heading, Distance(0.4), /*recule=*/false);
    Position rev = straightLineTarget(cur, heading, Distance(0.4), /*recule=*/true);
    // Forward and reverse displacements are exact negatives of each other.
    EXPECT_NEAR(static_cast<double>(fwd.getX()) - static_cast<double>(cur.getX()),
                static_cast<double>(cur.getX()) - static_cast<double>(rev.getX()),
                1e-9);
    EXPECT_NEAR(static_cast<double>(fwd.getY()) - static_cast<double>(cur.getY()),
                static_cast<double>(cur.getY()) - static_cast<double>(rev.getY()),
                1e-9);
}

TEST(StraightLineTarget, AxisAlignedHeadings)
{
    Position origin = pos(0, 0);
    Position east = straightLineTarget(origin, Angle(0), Distance(1.0), /*recule=*/false);
    EXPECT_NEAR(static_cast<double>(east.getX()), 1.0, 1e-9);
    EXPECT_NEAR(static_cast<double>(east.getY()), 0.0, 1e-9);

    Position north = straightLineTarget(origin, Angle(M_PI / 2), Distance(1.0), /*recule=*/false);
    EXPECT_NEAR(static_cast<double>(north.getX()), 0.0, 1e-9);
    EXPECT_NEAR(static_cast<double>(north.getY()), 1.0, 1e-9);
}

// ---------------------------------------------------------------------------
// maxSpeedAtArrival
// ---------------------------------------------------------------------------

TEST(MaxSpeedAtArrival, PassThroughPointDoesNotFullyStop)
{
    EXPECT_GT(maxSpeedAtArrival(Etape::EtapeType::POINT_PASSAGE), 0.f);
}

TEST(MaxSpeedAtArrival, NonPassThroughBrakesToZero)
{
    EXPECT_FLOAT_EQ(maxSpeedAtArrival(Etape::EtapeType::DEPART), 0.f);
}

// ---------------------------------------------------------------------------
// isParkedAt
// ---------------------------------------------------------------------------

TEST(IsParkedAt, TrueWhenInsideRadiusOfASpot)
{
    EXPECT_TRUE(isParkedAt(pos(0, 0), { pos(0.3, 0.0) }, Distance(0.5)));
}

TEST(IsParkedAt, FalseWhenOutsideEverySpot)
{
    EXPECT_FALSE(isParkedAt(pos(0, 0), { pos(1.0, 0.0), pos(0.0, 1.0) }, Distance(0.5)));
}

TEST(IsParkedAt, FalseWhenNoSpots)
{
    EXPECT_FALSE(isParkedAt(pos(0, 0), {}, Distance(0.5)));
}

TEST(IsParkedAt, TrueWhenAnyOfSeveralSpotsMatches)
{
    EXPECT_TRUE(isParkedAt(pos(0, 0), { pos(5.0, 5.0), pos(0.1, 0.1) }, Distance(0.5)));
}

// ---------------------------------------------------------------------------
// wallContact (recalage bordure)
// ---------------------------------------------------------------------------

TEST(WallContact, BackToLowXWallFacesInsideTheTable)
{
    const auto c = wallContact(Wall::X_MIN, true, 0.1);
    EXPECT_TRUE(c.x_axis);
    EXPECT_NEAR(c.coordinate, -1.4, 1e-9);
    EXPECT_NEAR(static_cast<double>(c.heading), 0., 1e-9); // facing +x
}

TEST(WallContact, BackToHighXWallFacesInsideTheTable)
{
    const auto c = wallContact(Wall::X_MAX, true, 0.1);
    EXPECT_TRUE(c.x_axis);
    EXPECT_NEAR(c.coordinate, 1.4, 1e-9);
    EXPECT_NEAR(std::abs(static_cast<double>(c.heading)), M_PI, 1e-9); // facing -x
}

TEST(WallContact, BackToYWalls)
{
    const auto low = wallContact(Wall::Y_MIN, true, 0.1);
    EXPECT_FALSE(low.x_axis);
    EXPECT_NEAR(low.coordinate, -0.9, 1e-9);
    EXPECT_NEAR(static_cast<double>(low.heading), M_PI / 2, 1e-9); // facing +y

    const auto high = wallContact(Wall::Y_MAX, true, 0.1);
    EXPECT_FALSE(high.x_axis);
    EXPECT_NEAR(high.coordinate, 0.9, 1e-9);
    EXPECT_NEAR(static_cast<double>(high.heading), -M_PI / 2, 1e-9); // facing -y
}

TEST(WallContact, FrontContactFacesTheWallAtTheSameCoordinate)
{
    const auto back = wallContact(Wall::X_MIN, true, 0.1);
    const auto front = wallContact(Wall::X_MIN, false, 0.1);
    EXPECT_DOUBLE_EQ(back.coordinate, front.coordinate);
    EXPECT_NEAR(
      std::abs(static_cast<double>(AngleTools::diffAngle(back.heading, front.heading))), M_PI, 1e-9);
}

// ---------------------------------------------------------------------------
// recalageWalls
// ---------------------------------------------------------------------------

TEST(RecalageWalls, BlueStartsWithTheLowXWall)
{
    const auto walls = goal_logic::recalageWalls(true);
    EXPECT_EQ(walls.first, Wall::X_MIN);
    EXPECT_EQ(walls.second, Wall::Y_MIN);
}

TEST(RecalageWalls, YellowStartsWithTheLowYWall)
{
    const auto walls = goal_logic::recalageWalls(false);
    EXPECT_EQ(walls.first, Wall::Y_MIN);
    EXPECT_EQ(walls.second, Wall::X_MAX);
}

TEST(RecalageWalls, TwoPerpendicularWallsGiveBothCoordinates)
{
    // One wall per axis, or x, y and the heading cannot all be known
    for (bool is_blue : { true, false })
    {
        const auto walls = goal_logic::recalageWalls(is_blue);
        EXPECT_NE(wallContact(walls.first, true, 0.1).x_axis,
                  wallContact(walls.second, true, 0.1).x_axis);
    }
}

// ---------------------------------------------------------------------------
// ContactDetector
// ---------------------------------------------------------------------------

namespace
{
// min travel 2 cm, still = less than 2 mm, for 0.3 s (the values of recalage.cpp)
goal_logic::ContactDetector makeDetector(double x = 0., double t = 0.)
{
    return goal_logic::ContactDetector(pos(x, 0.), t, 0.02, 0.002, 0.3);
}
} // namespace

TEST(ContactDetector, NoContactWhileTheRobotKeepsMoving)
{
    auto detector = makeDetector();
    for (int i = 1; i <= 100; ++i)
    {
        // 5 cm/s: 2.5 mm per 50 ms, above the 2 mm of stillness
        EXPECT_FALSE(detector.update(pos(-0.0025 * i, 0.), 0.05 * i));
    }
    EXPECT_TRUE(detector.hasMoved());
}

TEST(ContactDetector, ContactWhenTheRobotStopsAfterMoving)
{
    auto detector = makeDetector();
    double t = 0.;
    for (int i = 1; i <= 10; ++i) // 10 cm in 0.5 s
    {
        t = 0.05 * i;
        EXPECT_FALSE(detector.update(pos(-0.01 * i, 0.), t));
    }
    // Stopped at x = -0.1: contact only after 0.3 s
    bool contact = false;
    double contact_time = 0.;
    for (int i = 1; i <= 20 && !contact; ++i)
    {
        contact = detector.update(pos(-0.1, 0.), t + 0.05 * i);
        contact_time = 0.05 * i;
    }
    EXPECT_TRUE(contact);
    EXPECT_NEAR(contact_time, 0.3, 0.051);
}

TEST(ContactDetector, RobotThatNeverStartsIsNotAtTheWall)
{
    // Motors off, wheels blocked: still, but never moved
    auto detector = makeDetector();
    for (int i = 1; i <= 200; ++i)
    {
        EXPECT_FALSE(detector.update(pos(0., 0.), 0.05 * i));
    }
    EXPECT_FALSE(detector.hasMoved());
}

TEST(ContactDetector, MovingLessThanTheMinimumTravelIsNotAContact)
{
    auto detector = makeDetector();
    EXPECT_FALSE(detector.update(pos(-0.015, 0.), 0.05));
    for (int i = 2; i <= 100; ++i)
    {
        EXPECT_FALSE(detector.update(pos(-0.015, 0.), 0.05 * i));
    }
    EXPECT_FALSE(detector.hasMoved());
}

TEST(ContactDetector, ASlowCreepRestartsTheStillnessTimer)
{
    auto detector = makeDetector();
    EXPECT_FALSE(detector.update(pos(-0.05, 0.), 0.1)); // moved 5 cm
    EXPECT_FALSE(detector.update(pos(-0.05, 0.), 0.3));
    // A new 3 mm step at t = 0.35 s: the 0.3 s start again from there
    EXPECT_FALSE(detector.update(pos(-0.053, 0.), 0.35));
    EXPECT_FALSE(detector.update(pos(-0.053, 0.), 0.6));
    EXPECT_TRUE(detector.update(pos(-0.053, 0.), 0.66));
}

TEST(ContactDetector, SmallJitterIsStillStill)
{
    auto detector = makeDetector();
    detector.update(pos(-0.05, 0.), 0.1);
    EXPECT_FALSE(detector.update(pos(-0.0505, 0.), 0.2));
    EXPECT_TRUE(detector.update(pos(-0.0495, 0.001), 0.45)); // < 2 mm from the reference
}

TEST(ContactDetector, TravelIsMeasuredInAStraightLineFromTheStart)
{
    auto detector = makeDetector(1., 0.);
    detector.update(pos(1., 0.03), 0.1);
    detector.update(pos(1.04, 0.03), 0.2);
    EXPECT_NEAR(detector.travel(), 0.05, 1e-9); // 3-4-5
}

TEST(ContactDetector, SlippingOdometryNeverDetectsTheContact)
{
    // What the simulation did: the chassis is blocked by the wall but the odometry (driven
    // wheels) keeps advancing: the stillness cannot see the wall, hence the travel bound
    auto detector = makeDetector();
    for (int i = 1; i <= 100; ++i)
    {
        EXPECT_FALSE(detector.update(pos(-0.005 * i, 0.), 0.05 * i)); // 10 cm/s forever
    }
}

// The simulation: contact also declared after max_travel (distance to the wall + margin)
TEST(ContactDetector, TravelBoundEndsThePushOfASlippingOdometry)
{
    goal_logic::ContactDetector detector(pos(0., 0.), 0., 0.02, 0.002, 0.3, 0.2);
    for (int i = 1; i <= 39; ++i)
    {
        EXPECT_FALSE(detector.update(pos(-0.005 * i, 0.), 0.05 * i)); // 19.5 cm
    }
    EXPECT_FALSE(detector.endedByTravelBound());
    EXPECT_TRUE(detector.update(pos(-0.2, 0.), 2.));
    EXPECT_TRUE(detector.endedByTravelBound());
}

TEST(ContactDetector, TravelBoundIsOffByDefault)
{
    auto detector = makeDetector();
    EXPECT_FALSE(detector.update(pos(-5., 0.), 1.)); // far beyond any wall
    EXPECT_FALSE(detector.endedByTravelBound());
}

TEST(ContactDetector, StillnessBeforeTheBoundIsNotReportedAsTheBound)
{
    goal_logic::ContactDetector detector(pos(0., 0.), 0., 0.02, 0.002, 0.3, 0.5);
    detector.update(pos(-0.1, 0.), 0.1);
    EXPECT_TRUE(detector.update(pos(-0.1, 0.), 0.5)); // still for 0.4 s
    EXPECT_FALSE(detector.endedByTravelBound());
}

// ---------------------------------------------------------------------------
// checkCorrection
// ---------------------------------------------------------------------------

namespace
{
constexpr double MAX_DIST = 0.15;
const double MAX_ANGLE = 20. * M_PI / 180.;
using goal_logic::CorrectionCheck;
} // namespace

TEST(CheckCorrection, SmallCorrectionIsAccepted)
{
    double d = 0., a = 0.;
    EXPECT_EQ(goal_logic::checkCorrection(
                -1.37, -1.396, Angle(0.), Angle(0.05), MAX_DIST, MAX_ANGLE, &d, &a),
              CorrectionCheck::OK);
    EXPECT_NEAR(d, 0.026, 1e-9);
    EXPECT_NEAR(a, 0.05, 1e-9);
}

TEST(CheckCorrection, DistanceLimitIsInclusive)
{
    EXPECT_EQ(goal_logic::checkCorrection(-1.25, -1.4, Angle(0.), Angle(0.), 0.15, MAX_ANGLE),
              CorrectionCheck::OK);
    EXPECT_EQ(goal_logic::checkCorrection(-1.24, -1.4, Angle(0.), Angle(0.), 0.15, MAX_ANGLE),
              CorrectionCheck::TOO_FAR);
}

TEST(CheckCorrection, TooFarBothSides)
{
    // The robot may be too far from the wall or past it
    EXPECT_EQ(goal_logic::checkCorrection(-1.1, -1.4, Angle(0.), Angle(0.), MAX_DIST, MAX_ANGLE),
              CorrectionCheck::TOO_FAR);
    EXPECT_EQ(goal_logic::checkCorrection(-1.6, -1.4, Angle(0.), Angle(0.), MAX_DIST, MAX_ANGLE),
              CorrectionCheck::TOO_FAR);
}

TEST(CheckCorrection, TooRotated)
{
    EXPECT_EQ(goal_logic::checkCorrection(
                -1.4, -1.4, Angle(0.), Angle(0.5), MAX_DIST, MAX_ANGLE),
              CorrectionCheck::TOO_ROTATED);
    EXPECT_EQ(goal_logic::checkCorrection(
                -1.4, -1.4, Angle(0.), Angle(-0.5), MAX_DIST, MAX_ANGLE),
              CorrectionCheck::TOO_ROTATED);
}

TEST(CheckCorrection, HeadingWrapsAroundPi)
{
    // X_MAX wall: heading pi. +-pi are the same heading, 3 deg apart through the wrap
    const double three_deg = 3. * M_PI / 180.;
    EXPECT_EQ(goal_logic::checkCorrection(
                1.4, 1.4, Angle(M_PI), Angle(-M_PI + three_deg), MAX_DIST, MAX_ANGLE),
              CorrectionCheck::OK);
    EXPECT_EQ(goal_logic::checkCorrection(
                1.4, 1.4, Angle(M_PI), Angle(M_PI - three_deg), MAX_DIST, MAX_ANGLE),
              CorrectionCheck::OK);
    EXPECT_EQ(goal_logic::checkCorrection(
                1.4, 1.4, Angle(M_PI), Angle(0.), MAX_DIST, MAX_ANGLE),
              CorrectionCheck::TOO_ROTATED);
}

TEST(CheckCorrection, OutputsAreOptional)
{
    EXPECT_EQ(goal_logic::checkCorrection(0., 0., Angle(0.), Angle(0.), MAX_DIST, MAX_ANGLE),
              CorrectionCheck::OK);
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
