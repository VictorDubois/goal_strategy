#include <goal_strategy/ventouseurCote.h>
#include <rclcpp/clock.hpp>
#include <rclcpp/time.hpp>
#include <thread>

#define AX12_IN 200
#define AX12_OUT 550

VentouseurCote::VentouseurCote(Position a_relative_position_in_front,
                               Position a_relative_position_inside,
                               std::shared_ptr<AX12> a_ax12_1,
                               std::shared_ptr<Pump> a_pump_1)
  : m_relative_position_in_front(a_relative_position_in_front)
  , m_relative_position_inside(a_relative_position_inside)
  , m_relative_position(a_relative_position_in_front)
  , m_ax12_1(a_ax12_1)
  , m_pump_1(a_pump_1)
{
}

void VentouseurCote::setInFront()
{
    m_relative_position = m_relative_position_in_front;
}
void VentouseurCote::setInside()
{
    m_relative_position = m_relative_position_inside;
}

/*
 * Returns the reach of VentouseurCote, with respect to the center of the robot
 */
float VentouseurCote::getReach()
{
    return m_relative_position.getNorme();
}

Angle VentouseurCote::getAngle()
{
    return m_relative_position.getAngle();
}

void VentouseurCote::auto_initVentouseurCote()
{
    auto init_ventouseur_cote_thread = std::thread(&VentouseurCote::initVentouseurCote, this);
    init_ventouseur_cote_thread.detach();
}

void VentouseurCote::initVentouseurCote()
{
    wait_for_mutex();
    unsigned int l_speed = 250;

    // close grabbers before turning

    m_ax12_1->setCurrentLimit(AX12_CURRENT::MAX_CURRENT);
    m_ax12_1->set(AX12_IN, l_speed);

    m_pump_1->release();
    release_mutex();
}

bool VentouseurCote::grab_pierres(bool /*a_do_sleep*/)
{
    wait_for_mutex();

    unsigned int l_speed = 250;

    m_ax12_1->setCurrentLimit(AX12_CURRENT::OPEN_CLAW);
    m_ax12_1->set(AX12_OUT, l_speed);

    m_pump_1->setPumping(true);

    usleep(1.0e6);

    m_ax12_1->set(AX12_IN, l_speed);

    release_mutex();
    return true;
}

bool VentouseurCote::drop_pierres(bool /*a_do_sleep*/)
{
    wait_for_mutex();

    bool success = true;
    unsigned int l_speed = 250;

    m_ax12_1->set(AX12_OUT, l_speed);

    usleep(1.0e6);

    m_pump_1->release();
    usleep(1.0e6);
    m_ax12_1->set(AX12_IN, l_speed);
    release_mutex();
    return success;
}
void VentouseurCote::wait_for_mutex()
{
    while (m_mutexTaken)
    {
        usleep(10000);
    }
    m_mutexTaken = true;
}

void VentouseurCote::release_mutex()
{
    m_mutexTaken = false;
}

void VentouseurCote::conditionnal_sleep(uint a_microseconds, bool a_do_sleep)
{
    if (a_do_sleep)
    {
        usleep(a_microseconds);
    }
}
