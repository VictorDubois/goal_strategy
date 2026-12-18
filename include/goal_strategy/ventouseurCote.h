#pragma once
#include "AX12.h"
#include "krabilib/strategie/strategiev3.h"
#include "pump.h"
#include "servomotor.h"
#include "stepper.h"

class VentouseurCote
{
public:
    VentouseurCote() {};
    VentouseurCote(Position a_relative_position_in_front,
                   Position a_relative_position_inside,
                   std::shared_ptr<AX12> a_ax12_1,
                   std::shared_ptr<Pump> a_pump_1);

    bool grab_pierres(bool a_do_sleep = true);
    bool drop_pierres(bool a_do_sleep = true);
    void setInFront();
    void setInside();
    float getReach();
    Angle getAngle();
    void auto_initVentouseurCote();

    void initVentouseurCote();

    void updateAX12Infos(int16_t a_current_position,
                         uint8_t a_present_temperature,
                         uint16_t a_present_current,
                         uint8_t a_moving,
                         uint8_t AX12_ID)
    {
        switch (AX12_ID)
        {
        case 1:
            m_ax12_1->updateInfos(
              a_current_position, a_present_temperature, a_present_current, a_moving);
            break;
        default:
            break;
        }
    };

private:
    void conditionnal_sleep(uint a_microseconds, bool a_do_sleep);
    void wait_for_mutex();
    void release_mutex();

    Position m_relative_position_in_front;
    Position m_relative_position_inside;
    Position m_relative_position;
    std::shared_ptr<AX12> m_ax12_1;
    std::shared_ptr<Pump> m_pump_1;

    uint8_t m_caisse_detected = 0;
    bool m_billig_init_done = false;

    bool m_mutexTaken = false;
};
