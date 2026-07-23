/*
    ViVi Firmware 2.1 Industrial
    ESP8266 system, Wi-Fi and service management.
*/
#ifndef PLEN2_SYSTEM_H
#define PLEN2_SYSTEM_H

#include <Arduino.h>

class Stream;

#define DEVICE_NAME ("ViVi Robot")
#define CODE_NAME ("Cytisus Industrial")
#define VERSION ("2.1.0")

#define CLOCK_WISE false
#define CHECK_BATTERY true

#define DEBUG (false)
#define DEBUG_LESS (false)
#define DEBUG_HARD (false)

#ifndef VIVI_ENABLE_WEB_EDITOR
#define VIVI_ENABLE_WEB_EDITOR 0
#endif

#ifndef VIVI_ENABLE_OTA_UPDATE
#define VIVI_ENABLE_OTA_UPDATE 0
#endif

namespace PLEN2
{
class System;
}

class PLEN2::System
{
private:
    inline static long SERIAL_BAUDRATE() { return 115200L; }

public:
    System();

    static Stream& SystemSerial();
    static Stream& inputSerial();
    static Stream& outputSerial();
    static Stream& debugSerial();

    static bool tcp_available();
    static char tcp_read();
    static bool tcp_connected();

    static void setup_smartconfig();
    static void smart_config(); // compatibility alias
    static void service();
    static void StartAp();
    static void handleClient();
    static void dump();
};

#endif
