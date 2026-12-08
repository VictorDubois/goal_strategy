#ifndef MEDIUMLEVELACTION_H_INCLUDED
#define MEDIUMLEVELACTION_H_INCLUDED

#include "krabilib/pose.h"
#include "krabilib/position.h"
#include "krabilib/strategie/etape.h"

class Etape;
class MediumLevelAction
{
public:
    MediumLevelAction(Position goalPos = Position({ 0, 0 }), bool goBack = false);
    virtual ~MediumLevelAction();

    virtual int update() = 0;
    virtual bool getGoBack();
    virtual void collisionAvoided();
    virtual void reset();
    void setGoBack(bool val);

    Position getGoalPosition();

    /** @brief Pose the robot must reach to perform the action. Overridden by the actions that
     * store a full pose; the default has the goal position and a zero angle. */
    virtual Pose getGoalPose();

    /** @brief Center of the game element (used for display). Defaults to the goal pose. */
    virtual Pose getAreaCenter();

    virtual Etape::EtapeType getType();

    /** @brief Met à jour le temps restant avant la fin du match */
    void updateTime(int millisecondesRestantes);

protected:
    Position goalPosition;
    int status;
    bool goBack;

    /** @brief temps restant avant la fin du match */
    int millisecondesRestantes;

private:
};

#endif // MEDIUMLEVELACTION_H_INCLUDED
