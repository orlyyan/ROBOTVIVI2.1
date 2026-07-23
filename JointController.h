/*
    ViVi Firmware 2.1 Industrial
    Joint management for the ESP8266 ViVi controller.
    Original PLEN2 code released under the MIT License.
*/
#ifndef PLEN2_JOINT_CONTROLLER_H
#define PLEN2_JOINT_CONTROLLER_H

#include <Arduino.h>

#define USE_DIGTAL_SERVO 0

namespace PLEN2
{
class JointController;
}

class PLEN2::JointController
{
public:
    enum
    {
        SUM = 24,
        ANGLE_MIN = -800,
        ANGLE_MAX = 800,
        ANGLE_NEUTRAL = 0
    };

private:
    static const int INIT_FLAG_ADDRESS = 0;
    static const uint8_t INIT_FLAG_VALUE = 2;
    static const int SETTINGS_HEAD_ADDRESS = 1;
    static const uint32_t STARTUP_HOLD_MS = 500;

    class JointSetting
    {
    public:
        int MIN;
        int MAX;
        int HOME;

        JointSetting()
            : MIN(ANGLE_MIN)
            , MAX(ANGLE_MAX)
            , HOME(ANGLE_NEUTRAL)
        {
        }
    };

    JointSetting m_SETTINGS[SUM];

    static int m_pwms[SUM];
    static int m_last_pwms[SUM];
    static bool m_pwm_pending;
    static bool m_outputs_enabled;
    static bool m_gpio_servos_attached;
    static uint32_t m_last_update_ms;
    static uint32_t m_enable_after_ms;
    static uint32_t m_last_eye_ms;

    static bool deadlineReached(uint32_t now, uint32_t deadline);
    static uint8_t servoChannel(uint8_t joint_id);
    static void attachDirectServos();

public:
    class Multiplexer
    {
    public:
        inline static int SUM() { return 3; }
        inline static int SELECTABLE_LINES() { return 8; }
    };

#if USE_DIGTAL_SERVO
    inline static int PWM_FREQ() { return 320; }
    inline static int PWM_MIN() { return 1100; }
    inline static int PWM_MAX() { return 2700; }
    inline static int PWM_NEUTRAL() { return 1900; }
#else
    inline static int PWM_FREQ() { return 60; }
    inline static int PWM_MIN() { return 175; }
    inline static int PWM_MAX() { return 575; }
    inline static int PWM_NEUTRAL() { return 375; }
#endif

    volatile static bool m_1cycle_finished;

    JointController();

    void Init();
    void loadSettings();
    void resetSettings();

    const int& getMinAngle(unsigned char joint_id);
    const int& getMaxAngle(unsigned char joint_id);
    const int& getHomeAngle(unsigned char joint_id);

    bool setMinAngle(unsigned char joint_id, int angle);
    bool setMaxAngle(unsigned char joint_id, int angle);
    bool setHomeAngle(unsigned char joint_id, int angle);
    bool setAngle(unsigned char joint_id, int angle);
    bool setAngleDiff(unsigned char joint_id, int angle_diff);

    void dump();

    // Called on every loop iteration. It schedules 40 ms servo cycles using millis().
    static void service();

    // Compatibility entry points retained for code built against previous revisions.
    static void requestUpdate();
    static void flushToServos();
    static void updateAngle();
    static void updateEyes();

    static void forceRefresh();
    static bool outputsEnabled();
};

#endif
