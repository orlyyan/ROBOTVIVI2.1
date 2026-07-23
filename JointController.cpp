/*
    ViVi Firmware 2.1 Industrial
    Non-blocking and differential servo output layer.
    Original PLEN2 code released under the MIT License.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <Adafruit_PWMServoDriver.h>
#include <limits.h>
#include <stddef.h>

#include "Pin.h"
#include "Profiler.h"
#include "System.h"
#include "JointController.h"
#include "ExternalFs.h"
#include "Motion.h"

namespace
{
Adafruit_PWMServoDriver pwm;
Servo GPIO12SERVO;
Servo GPIO14SERVO;

int eye_enable = 1;
uint8_t eye_count = 3;

namespace Shared
{
using namespace PLEN2;

const int16_t SETTINGS_INITIAL[] PROGMEM =
{
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,  -40,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,  245,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,  470,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, -100,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, -205,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,   50,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,  445,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,  245,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,  -75,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, JointController::ANGLE_NEUTRAL,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, JointController::ANGLE_NEUTRAL,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, JointController::ANGLE_NEUTRAL,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,   15,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,  -70,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, -390,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,  250,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,  195,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, -105,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, -510,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, -305,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX,   60,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, JointController::ANGLE_NEUTRAL,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, JointController::ANGLE_NEUTRAL,
    JointController::ANGLE_MIN, JointController::ANGLE_MAX, JointController::ANGLE_NEUTRAL
};

const uint8_t SERVO_MAP[JointController::SUM] PROGMEM =
{
    16, 7, 6, 5, 4, 3, 2, 1, 0, 18, 19, 20,
    17, 8, 9, 10, 11, 12, 13, 14, 15, 21, 22, 23
};

const int ERROR_LVALUE = -32768;

int initialSetting(uint8_t joint_id, uint8_t field)
{
    return static_cast<int>(pgm_read_word(SETTINGS_INITIAL + (joint_id * 3) + field));
}

int angleToPwm(uint8_t joint_id, int angle)
{
    if ((joint_id == 0) || (joint_id == 12))
    {
#if CLOCK_WISE
        return 90 + (angle / 10);
#else
        return 90 - (angle / 10);
#endif
    }

    return map(
        angle,
        JointController::ANGLE_MIN,
        JointController::ANGLE_MAX,
#if CLOCK_WISE
        JointController::PWM_MIN(),
        JointController::PWM_MAX()
#else
        JointController::PWM_MAX(),
        JointController::PWM_MIN()
#endif
    );
}
}
}

extern File fp_config;

volatile bool PLEN2::JointController::m_1cycle_finished = false;
int PLEN2::JointController::m_pwms[PLEN2::JointController::SUM] = {0};
int PLEN2::JointController::m_last_pwms[PLEN2::JointController::SUM] = {0};
bool PLEN2::JointController::m_pwm_pending = false;
bool PLEN2::JointController::m_outputs_enabled = false;
bool PLEN2::JointController::m_gpio_servos_attached = false;
uint32_t PLEN2::JointController::m_last_update_ms = 0;
uint32_t PLEN2::JointController::m_enable_after_ms = 0;
uint32_t PLEN2::JointController::m_last_eye_ms = 0;

PLEN2::JointController::JointController()
{
}

bool PLEN2::JointController::deadlineReached(uint32_t now, uint32_t deadline)
{
    return static_cast<int32_t>(now - deadline) >= 0;
}

uint8_t PLEN2::JointController::servoChannel(uint8_t joint_id)
{
    return pgm_read_byte(Shared::SERVO_MAP + joint_id);
}

void PLEN2::JointController::attachDirectServos()
{
    if (m_gpio_servos_attached)
    {
        return;
    }

    GPIO12SERVO.attach(Pin::PWM_OUT_12());
    GPIO14SERVO.attach(Pin::PWM_OUT_14());
    m_gpio_servos_attached = true;
}

void PLEN2::JointController::Init()
{
    pinMode(Pin::PCA9685_ENABLE(), OUTPUT);
    digitalWrite(Pin::PCA9685_ENABLE(), HIGH); // OE high: outputs disabled during startup.

    pinMode(Pin::LED(), OUTPUT);
    digitalWrite(Pin::LED(), HIGH);

    Wire.begin(4, 5);
    Wire.setClock(400000);

    pwm.begin();
    pwm.setPWMFreq(PWM_FREQ());

    for (uint8_t joint_id = 0; joint_id < SUM; ++joint_id)
    {
        m_SETTINGS[joint_id].MIN = Shared::initialSetting(joint_id, 0);
        m_SETTINGS[joint_id].MAX = Shared::initialSetting(joint_id, 1);
        m_SETTINGS[joint_id].HOME = Shared::initialSetting(joint_id, 2);
        m_pwms[joint_id] = INT_MIN;
        m_last_pwms[joint_id] = INT_MIN;
    }

    const uint32_t now = millis();
    m_last_update_ms = now;
    m_last_eye_ms = now;
    m_enable_after_ms = now + STARTUP_HOLD_MS;
    m_outputs_enabled = false;
    m_pwm_pending = true;
}

void PLEN2::JointController::loadSettings()
{
#if DEBUG
    volatile Utility::Profiler p(F("JointController::loadSettings()"));
#endif

    unsigned char* filler = reinterpret_cast<unsigned char*>(m_SETTINGS);

    if (ExternalFs::readByte(INIT_FLAG_ADDRESS, fp_config) != INIT_FLAG_VALUE)
    {
        resetSettings();
#if DEBUG
        System::debugSerial().println(F("joint settings initialized"));
#endif
    }
    else
    {
        const int read_count = ExternalFs::read(
            SETTINGS_HEAD_ADDRESS,
            sizeof(m_SETTINGS),
            filler,
            fp_config
        );

        if (read_count != static_cast<int>(sizeof(m_SETTINGS)))
        {
            resetSettings();
        }
#if DEBUG
        else
        {
            System::debugSerial().println(F("joint settings loaded"));
        }
#endif
    }

    for (uint8_t joint_id = 0; joint_id < SUM; ++joint_id)
    {
        setAngle(joint_id, m_SETTINGS[joint_id].HOME);
    }

    forceRefresh();
}

void PLEN2::JointController::resetSettings()
{
#if DEBUG
    volatile Utility::Profiler p(F("JointController::resetSettings()"));
#endif

    const bool flag_written =
        (ExternalFs::writeByte(INIT_FLAG_ADDRESS, INIT_FLAG_VALUE, fp_config) == 1);

    for (uint8_t joint_id = 0; joint_id < SUM; ++joint_id)
    {
        m_SETTINGS[joint_id].MIN = Shared::initialSetting(joint_id, 0);
        m_SETTINGS[joint_id].MAX = Shared::initialSetting(joint_id, 1);
        m_SETTINGS[joint_id].HOME = Shared::initialSetting(joint_id, 2);
        setAngle(joint_id, m_SETTINGS[joint_id].HOME);
    }

    const int settings_written = ExternalFs::write(
        SETTINGS_HEAD_ADDRESS,
        sizeof(m_SETTINGS),
        reinterpret_cast<const unsigned char*>(m_SETTINGS),
        fp_config
    );

    if (!flag_written || (settings_written != static_cast<int>(sizeof(m_SETTINGS))))
    {
        System::outputSerial().println(F("joint settings persistence failed"));
    }

    forceRefresh();
}

const int& PLEN2::JointController::getMinAngle(unsigned char joint_id)
{
    if (joint_id >= SUM)
    {
        return Shared::ERROR_LVALUE;
    }
    return m_SETTINGS[joint_id].MIN;
}

const int& PLEN2::JointController::getMaxAngle(unsigned char joint_id)
{
    if (joint_id >= SUM)
    {
        return Shared::ERROR_LVALUE;
    }
    return m_SETTINGS[joint_id].MAX;
}

const int& PLEN2::JointController::getHomeAngle(unsigned char joint_id)
{
    if (joint_id >= SUM)
    {
        return Shared::ERROR_LVALUE;
    }
    return m_SETTINGS[joint_id].HOME;
}

bool PLEN2::JointController::setMinAngle(unsigned char joint_id, int angle)
{
    if ((joint_id >= SUM) || (angle >= m_SETTINGS[joint_id].MAX) || (angle < ANGLE_MIN))
    {
        return false;
    }

    m_SETTINGS[joint_id].MIN = angle;
    unsigned char* field = reinterpret_cast<unsigned char*>(&m_SETTINGS[joint_id].MIN);
    const ptrdiff_t offset = field - reinterpret_cast<unsigned char*>(m_SETTINGS);

    return ExternalFs::write(
        SETTINGS_HEAD_ADDRESS + static_cast<unsigned int>(offset),
        sizeof(m_SETTINGS[joint_id].MIN),
        field,
        fp_config
    ) > 0;
}

bool PLEN2::JointController::setMaxAngle(unsigned char joint_id, int angle)
{
    if ((joint_id >= SUM) || (angle <= m_SETTINGS[joint_id].MIN) || (angle > ANGLE_MAX))
    {
        return false;
    }

    m_SETTINGS[joint_id].MAX = angle;
    unsigned char* field = reinterpret_cast<unsigned char*>(&m_SETTINGS[joint_id].MAX);
    const ptrdiff_t offset = field - reinterpret_cast<unsigned char*>(m_SETTINGS);

    return ExternalFs::write(
        SETTINGS_HEAD_ADDRESS + static_cast<unsigned int>(offset),
        sizeof(m_SETTINGS[joint_id].MAX),
        field,
        fp_config
    ) > 0;
}

bool PLEN2::JointController::setHomeAngle(unsigned char joint_id, int angle)
{
    if ((joint_id >= SUM) || (angle < m_SETTINGS[joint_id].MIN) || (angle > m_SETTINGS[joint_id].MAX))
    {
        return false;
    }

    m_SETTINGS[joint_id].HOME = angle;
    unsigned char* field = reinterpret_cast<unsigned char*>(&m_SETTINGS[joint_id].HOME);
    const ptrdiff_t offset = field - reinterpret_cast<unsigned char*>(m_SETTINGS);

    return ExternalFs::write(
        SETTINGS_HEAD_ADDRESS + static_cast<unsigned int>(offset),
        sizeof(m_SETTINGS[joint_id].HOME),
        field,
        fp_config
    ) > 0;
}

bool PLEN2::JointController::setAngle(unsigned char joint_id, int angle)
{
    if (joint_id >= SUM)
    {
        return false;
    }

    angle = constrain(angle, m_SETTINGS[joint_id].MIN, m_SETTINGS[joint_id].MAX);
    const int target_pwm = Shared::angleToPwm(joint_id, angle);

    if (m_pwms[joint_id] != target_pwm)
    {
        m_pwms[joint_id] = target_pwm;
        m_pwm_pending = true;
    }

#if DEBUG_HARD
    System::debugSerial().print(F("joint="));
    System::debugSerial().print(static_cast<int>(joint_id));
    System::debugSerial().print(F(" angle="));
    System::debugSerial().print(angle);
    System::debugSerial().print(F(" pwm="));
    System::debugSerial().println(target_pwm);
#endif

    return true;
}

bool PLEN2::JointController::setAngleDiff(unsigned char joint_id, int angle_diff)
{
    if (joint_id >= SUM)
    {
        return false;
    }

    return setAngle(joint_id, angle_diff + m_SETTINGS[joint_id].HOME);
}

void PLEN2::JointController::dump()
{
    System::outputSerial().println(F("["));
    for (uint8_t joint_id = 0; joint_id < SUM; ++joint_id)
    {
        System::outputSerial().println(F("\t{"));
        System::outputSerial().print(F("\t\t\"max\": "));
        System::outputSerial().print(m_SETTINGS[joint_id].MAX);
        System::outputSerial().println(F(","));
        System::outputSerial().print(F("\t\t\"min\": "));
        System::outputSerial().print(m_SETTINGS[joint_id].MIN);
        System::outputSerial().println(F(","));
        System::outputSerial().print(F("\t\t\"home\": "));
        System::outputSerial().println(m_SETTINGS[joint_id].HOME);
        System::outputSerial().print(F("\t}"));
        System::outputSerial().println((joint_id + 1 < SUM) ? F(",") : F(""));
    }
    System::outputSerial().println(F("]"));
}

void PLEN2::JointController::service()
{
    const uint32_t now = millis();

    if ((now - m_last_update_ms) >= Motion::Frame::UPDATE_INTERVAL_MS)
    {
        m_last_update_ms = now;
        m_1cycle_finished = true;
        flushToServos();
    }

    if ((now - m_last_eye_ms) >= 1000UL)
    {
        m_last_eye_ms = now;
        updateEyes();
    }
}

void PLEN2::JointController::requestUpdate()
{
    m_1cycle_finished = true;
}

void PLEN2::JointController::flushToServos()
{
    const uint32_t now = millis();
    if (!m_outputs_enabled && !deadlineReached(now, m_enable_after_ms))
    {
        return;
    }

    if (!m_pwm_pending && m_outputs_enabled)
    {
        return;
    }

    if (!m_outputs_enabled)
    {
        attachDirectServos();
        forceRefresh();
    }

    for (uint8_t joint_id = 0; joint_id < SUM; ++joint_id)
    {
        const uint8_t channel = servoChannel(joint_id);
        if (channel < 16)
        {
            if (m_last_pwms[joint_id] != m_pwms[joint_id])
            {
                pwm.setPWM(channel, 0, m_pwms[joint_id]);
                m_last_pwms[joint_id] = m_pwms[joint_id];
            }
        }
        else if (channel == 16)
        {
            if (m_last_pwms[joint_id] != m_pwms[joint_id])
            {
                GPIO12SERVO.write(m_pwms[joint_id]);
                m_last_pwms[joint_id] = m_pwms[joint_id];
            }
        }
        else if (channel == 17)
        {
            if (m_last_pwms[joint_id] != m_pwms[joint_id])
            {
                GPIO14SERVO.write(m_pwms[joint_id]);
                m_last_pwms[joint_id] = m_pwms[joint_id];
            }
        }
    }

    m_pwm_pending = false;

    if (!m_outputs_enabled)
    {
        digitalWrite(Pin::PCA9685_ENABLE(), LOW);
        m_outputs_enabled = true;
    }
}

void PLEN2::JointController::updateAngle()
{
    requestUpdate();
}

void PLEN2::JointController::updateEyes()
{
    const bool connected = PLEN2::System::tcp_connected() || PLEN2::System::SystemSerial().available();

    if (connected)
    {
        if (eye_enable && (eye_count > 0))
        {
            digitalWrite(Pin::LED(), LOW);
            --eye_count;
            eye_enable = 0;
        }
        else if (eye_count > 0)
        {
            digitalWrite(Pin::LED(), HIGH);
            eye_enable = 1;
        }
    }
    else
    {
        eye_count = 3;
        eye_enable = 1;
        digitalWrite(Pin::LED(), HIGH);
    }
}

void PLEN2::JointController::forceRefresh()
{
    for (uint8_t joint_id = 0; joint_id < SUM; ++joint_id)
    {
        m_last_pwms[joint_id] = INT_MIN;
    }
    m_pwm_pending = true;
}

bool PLEN2::JointController::outputsEnabled()
{
    return m_outputs_enabled;
}
