/*
    ViVi Firmware 2.1 Industrial
    Non-blocking Wi-Fi state machine and bounded HTTP/SPIFFS handling.
    Original PLEN2 code released under the MIT License.
*/
#include <Arduino.h>
#include "System.h"

#include <ESP8266WiFi.h>
#include <WiFiUDP.h>
#include <WiFiClient.h>
#include <ESP8266WebServer.h>
#include <ESP8266mDNS.h>
#if VIVI_ENABLE_OTA_UPDATE
#include <ESP8266HTTPUpdateServer.h>
#endif
#include <FS.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "Pin.h"
#include "ExternalFs.h"
#include "Profiler.h"

#define PLEN2_SYSTEM_SERIAL Serial

extern File fp_syscfg;

namespace
{
const uint16_t TCP_PORT = 23;
const uint16_t BROADCAST_PORT = 6000;
const uint32_t STORED_WIFI_TIMEOUT_MS = 10000UL;
const uint32_t SMARTCONFIG_TIMEOUT_MS = 30000UL;
const uint32_t NETWORK_POLL_INTERVAL_MS = 100UL;
const uint32_t BROADCAST_INTERVAL_MS = 1000UL;
const size_t ROBOT_NAME_CAPACITY = 32;
const size_t WIFI_SSID_CAPACITY = 33;
const size_t WIFI_PSK_CAPACITY = 65;
const size_t FILE_PATH_CAPACITY = 128;

const char WIFI_PASSWORD[] PROGMEM = "12345678xyz";
const IPAddress BROADCAST_IP(255, 255, 255, 255);

enum NetworkState : uint8_t
{
    NETWORK_IDLE,
    NETWORK_CONNECTING_STORED,
    NETWORK_SMARTCONFIG,
    NETWORK_READY_STA,
    NETWORK_READY_AP
};

ESP8266WebServer httpServer(80);
#if VIVI_ENABLE_OTA_UPDATE
ESP8266HTTPUpdateServer httpUpdater;
#endif
WiFiServer tcp_server(TCP_PORT);
WiFiClient serverClient;
WiFiUDP udp;
File fsUploadFile;

NetworkState network_state = NETWORK_IDLE;
bool servers_started = false;
uint32_t network_state_started_ms = 0;
uint32_t last_network_poll_ms = 0;
uint32_t last_broadcast_ms = 0;
char robot_name[ROBOT_NAME_CAPACITY] = {0};
char stored_ssid[WIFI_SSID_CAPACITY] = {0};
char stored_psk[WIFI_PSK_CAPACITY] = {0};

bool elapsed(uint32_t now, uint32_t since, uint32_t interval)
{
    return (now - since) >= interval;
}

void buildRobotName(char* destination, size_t capacity, bool access_point_name)
{
    const char* prefix = "JRobot-";
    if (access_point_name)
    {
#if CLOCK_WISE
        prefix = "JRobot-M-";
#else
        prefix = "JRobot-N-";
#endif
    }

    snprintf(destination, capacity, "%s%06X", prefix, static_cast<unsigned int>(ESP.getChipId()));
}

bool readLine(File& file, char* destination, size_t capacity)
{
    if (!file || (destination == nullptr) || (capacity < 2))
    {
        return false;
    }

    size_t index = 0;
    while (file.available())
    {
        const int value = file.read();
        if (value < 0)
        {
            break;
        }

        const char character = static_cast<char>(value);
        if ((character == '\n') || (character == '\0'))
        {
            break;
        }
        if (character == '\r')
        {
            continue;
        }

        if (index + 1 >= capacity)
        {
            destination[0] = '\0';
            while (file.available())
            {
                const int remaining = file.read();
                if ((remaining == '\n') || (remaining == '\0') || (remaining < 0))
                {
                    break;
                }
            }
            return false;
        }

        destination[index++] = character;
    }

    destination[index] = '\0';
    return index > 0;
}

#if VIVI_ENABLE_WEB_EDITOR
bool copyStringBounded(const String& source, char* destination, size_t capacity)
{
    if ((destination == nullptr) || (capacity == 0) || (source.length() >= capacity))
    {
        if ((destination != nullptr) && (capacity > 0))
        {
            destination[0] = '\0';
        }
        return false;
    }

    source.toCharArray(destination, capacity);
    return true;
}
#endif


bool endsWithIgnoreCase(const char* text, const char* suffix)
{
    if ((text == nullptr) || (suffix == nullptr))
    {
        return false;
    }

    const size_t text_length = strlen(text);
    const size_t suffix_length = strlen(suffix);
    if (suffix_length > text_length)
    {
        return false;
    }

    const char* candidate = text + text_length - suffix_length;
    return strcasecmp(candidate, suffix) == 0;
}

const char* contentTypeForPath(const char* filename)
{
    if (httpServer.hasArg("download")) return "application/octet-stream";
    if (endsWithIgnoreCase(filename, ".htm")) return "text/html";
    if (endsWithIgnoreCase(filename, ".html")) return "text/html";
    if (endsWithIgnoreCase(filename, ".css")) return "text/css";
    if (endsWithIgnoreCase(filename, ".js")) return "application/javascript";
    if (endsWithIgnoreCase(filename, ".png")) return "image/png";
    if (endsWithIgnoreCase(filename, ".gif")) return "image/gif";
    if (endsWithIgnoreCase(filename, ".jpg")) return "image/jpeg";
    if (endsWithIgnoreCase(filename, ".jpeg")) return "image/jpeg";
    if (endsWithIgnoreCase(filename, ".ico")) return "image/x-icon";
    if (endsWithIgnoreCase(filename, ".xml")) return "text/xml";
    if (endsWithIgnoreCase(filename, ".pdf")) return "application/pdf";
    if (endsWithIgnoreCase(filename, ".zip")) return "application/zip";
    if (endsWithIgnoreCase(filename, ".gz")) return "application/gzip";
    return "text/plain";
}

bool normalizePath(const char* source, char* destination, size_t capacity)
{
    if ((source == nullptr) || (destination == nullptr) || (capacity < 2))
    {
        return false;
    }

    const size_t source_length = strlen(source);
    if (source_length == 0)
    {
        return false;
    }

    const bool needs_slash = source[0] != '/';
    const size_t required = source_length + (needs_slash ? 1U : 0U) + 1U;
    if (required > capacity)
    {
        return false;
    }

    if (needs_slash)
    {
        destination[0] = '/';
        memcpy(destination + 1, source, source_length + 1);
    }
    else
    {
        memcpy(destination, source, source_length + 1);
    }

    return strstr(destination, "..") == nullptr;
}

bool handleFileRead(const char* requested_path)
{
    char path[FILE_PATH_CAPACITY] = {0};
    if (!normalizePath(requested_path, path, sizeof(path)))
    {
        return false;
    }

    size_t length = strlen(path);
    if ((length > 0) && (path[length - 1] == '/'))
    {
        const char index_name[] = "index.htm";
        if ((length + sizeof(index_name)) > sizeof(path))
        {
            return false;
        }
        memcpy(path + length, index_name, sizeof(index_name));
        length += sizeof(index_name) - 1;
    }

#if DEBUG_LESS
    PLEN2_SYSTEM_SERIAL.print(F("handleFileRead: "));
    PLEN2_SYSTEM_SERIAL.println(path);
#endif

    char gzip_path[FILE_PATH_CAPACITY] = {0};
    const bool gzip_name_fits = (length + 4 + 1) <= sizeof(gzip_path);
    if (gzip_name_fits)
    {
        memcpy(gzip_path, path, length);
        memcpy(gzip_path + length, ".gz", 4);
    }

    const bool use_gzip = gzip_name_fits && SPIFFS.exists(gzip_path);
    const char* actual_path = use_gzip ? gzip_path : path;
    if (!use_gzip && !SPIFFS.exists(path))
    {
        return false;
    }

    File file = SPIFFS.open(actual_path, "r");
    if (!file)
    {
        return false;
    }

    httpServer.streamFile(file, contentTypeForPath(path));
    file.close();
    return true;
}

#if VIVI_ENABLE_WEB_EDITOR
void handleFileUpload()
{
    if (httpServer.uri() != "/edit")
    {
        return;
    }

    HTTPUpload& upload = httpServer.upload();
    if (upload.status == UPLOAD_FILE_START)
    {
        char upload_name[FILE_PATH_CAPACITY] = {0};
        if (!copyStringBounded(upload.filename, upload_name, sizeof(upload_name)))
        {
            return;
        }

        char normalized[FILE_PATH_CAPACITY] = {0};
        if (!normalizePath(upload_name, normalized, sizeof(normalized)))
        {
            return;
        }

        fsUploadFile = SPIFFS.open(normalized, "w");
    }
    else if (upload.status == UPLOAD_FILE_WRITE)
    {
        if (fsUploadFile)
        {
            fsUploadFile.write(upload.buf, upload.currentSize);
        }
    }
    else if (upload.status == UPLOAD_FILE_END)
    {
        if (fsUploadFile)
        {
            fsUploadFile.close();
        }
    }
}

bool pathFromArgument(uint8_t argument_index, char* destination, size_t capacity)
{
    const String argument = httpServer.arg(argument_index);
    char raw[FILE_PATH_CAPACITY] = {0};
    return copyStringBounded(argument, raw, sizeof(raw)) && normalizePath(raw, destination, capacity);
}

void handleFileDelete()
{
    if (httpServer.args() == 0)
    {
        httpServer.send(500, "text/plain", "BAD ARGS");
        return;
    }

    char path[FILE_PATH_CAPACITY] = {0};
    if (!pathFromArgument(0, path, sizeof(path)) || (strcmp(path, "/") == 0))
    {
        httpServer.send(500, "text/plain", "BAD PATH");
        return;
    }

    if (!SPIFFS.exists(path))
    {
        httpServer.send(404, "text/plain", "FileNotFound");
        return;
    }

    SPIFFS.remove(path);
    httpServer.send(200, "text/plain", "");
}

void handleFileCreate()
{
    if (httpServer.args() == 0)
    {
        httpServer.send(500, "text/plain", "BAD ARGS");
        return;
    }

    char path[FILE_PATH_CAPACITY] = {0};
    if (!pathFromArgument(0, path, sizeof(path)) || (strcmp(path, "/") == 0))
    {
        httpServer.send(500, "text/plain", "BAD PATH");
        return;
    }

    if (SPIFFS.exists(path))
    {
        httpServer.send(500, "text/plain", "FILE EXISTS");
        return;
    }

    File file = SPIFFS.open(path, "w");
    if (!file)
    {
        httpServer.send(500, "text/plain", "CREATE FAILED");
        return;
    }

    file.close();
    httpServer.send(200, "text/plain", "");
}

void handleFileList()
{
    if (!httpServer.hasArg("dir"))
    {
        httpServer.send(500, "text/plain", "BAD ARGS");
        return;
    }

    const String directory_argument = httpServer.arg("dir");
    char directory_raw[FILE_PATH_CAPACITY] = {0};
    char directory[FILE_PATH_CAPACITY] = {0};
    if (!copyStringBounded(directory_argument, directory_raw, sizeof(directory_raw)) ||
        !normalizePath(directory_raw, directory, sizeof(directory)))
    {
        httpServer.send(500, "text/plain", "BAD PATH");
        return;
    }

    Dir dir = SPIFFS.openDir(directory);
    httpServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
    httpServer.send(200, "application/json", "");
    httpServer.sendContent("[");

    bool first = true;
    while (dir.next())
    {
        File entry = dir.openFile("r");
        const char* entry_name = entry.name();
        if (entry_name == nullptr)
        {
            entry.close();
            continue;
        }

        if (!first)
        {
            httpServer.sendContent(",");
        }
        first = false;

        char item[FILE_PATH_CAPACITY + 48] = {0};
        const char* visible_name = (entry_name[0] == '/') ? entry_name + 1 : entry_name;
        snprintf(item, sizeof(item), "{\"type\":\"file\",\"name\":\"%s\"}", visible_name);
        httpServer.sendContent(item);
        entry.close();
        yield();
    }

    httpServer.sendContent("]");
}
#endif

void handleStatus()
{
    char json[128] = {0};
    snprintf(
        json,
        sizeof(json),
        "{\"heap\":%u,\"analog\":%d,\"gpio\":%lu}",
        static_cast<unsigned int>(ESP.getFreeHeap()),
        analogRead(A0),
        static_cast<unsigned long>(((GPI | GPO) & 0xFFFF) | ((GP16I & 0x01) << 16))
    );
    httpServer.send(200, "application/json", json);
}

void startServers()
{
    if (servers_started)
    {
        return;
    }

#if VIVI_ENABLE_WEB_EDITOR
    httpServer.on("/list", HTTP_GET, handleFileList);
    httpServer.on("/edit", HTTP_GET, []()
    {
        if (!handleFileRead("/edit.htm"))
        {
            httpServer.send(404, "text/plain", "FileNotFound");
        }
    });
    httpServer.on("/edit", HTTP_PUT, handleFileCreate);
    httpServer.on("/edit", HTTP_DELETE, handleFileDelete);
    httpServer.on("/edit", HTTP_POST, []()
    {
        httpServer.send(200, "text/plain", "");
    }, handleFileUpload);
#endif

    httpServer.on("/all", HTTP_GET, handleStatus);
    httpServer.onNotFound([]()
    {
        const String uri = httpServer.uri();
        if (!handleFileRead(uri.c_str()))
        {
            httpServer.send(404, "text/plain", "FileNotFound");
        }
    });

#if VIVI_ENABLE_OTA_UPDATE
    httpUpdater.setup(&httpServer);
#endif
    httpServer.begin();

    tcp_server.begin();
    tcp_server.setNoDelay(true);
    udp.begin(BROADCAST_PORT);

    servers_started = true;
    PLEN2::System::outputSerial().println(F("ViVi network services ready"));
}

void broadcastIdentity(uint32_t now)
{
    if (!servers_started || !elapsed(now, last_broadcast_ms, BROADCAST_INTERVAL_MS))
    {
        return;
    }

    last_broadcast_ms = now;
    if (udp.beginPacket(BROADCAST_IP, BROADCAST_PORT))
    {
        udp.write(reinterpret_cast<const uint8_t*>(robot_name), strlen(robot_name));
        udp.endPacket();
    }
}

void beginSmartConfig()
{
    WiFi.mode(WIFI_STA);
    WiFi.beginSmartConfig();
    network_state = NETWORK_SMARTCONFIG;
    network_state_started_ms = millis();
    PLEN2::System::outputSerial().println(F("SmartConfig active"));
}

void saveCurrentCredentials()
{
    if (!fp_syscfg)
    {
        return;
    }

    fp_syscfg.close();
    fp_syscfg = SPIFFS.open(SYSCFG_FILE, "w");
    if (fp_syscfg)
    {
        fp_syscfg.print(WiFi.SSID());
        fp_syscfg.write('\n');
        fp_syscfg.print(WiFi.psk());
        fp_syscfg.write('\n');
        fp_syscfg.flush();
        fp_syscfg.close();
    }
    fp_syscfg = SPIFFS.open(SYSCFG_FILE, "r+");
}
}

PLEN2::System::System()
{
    PLEN2_SYSTEM_SERIAL.begin(SERIAL_BAUDRATE());
    buildRobotName(robot_name, sizeof(robot_name), false);
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.mode(WIFI_STA);
}

void PLEN2::System::StartAp()
{
    char ap_name[ROBOT_NAME_CAPACITY] = {0};
    char password[sizeof(WIFI_PASSWORD)] = {0};
    buildRobotName(ap_name, sizeof(ap_name), true);
    strncpy_P(password, WIFI_PASSWORD, sizeof(password));
    password[sizeof(password) - 1] = '\0';

    WiFi.stopSmartConfig();
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_name, password);

    network_state = NETWORK_READY_AP;
    network_state_started_ms = millis();
    startServers();

    outputSerial().print(F("AP SSID: "));
    outputSerial().println(ap_name);
}

void PLEN2::System::setup_smartconfig()
{
    stored_ssid[0] = '\0';
    stored_psk[0] = '\0';

    bool credentials_available = false;
    if (fp_syscfg)
    {
        fp_syscfg.seek(0, SeekSet);
        const bool ssid_ok = readLine(fp_syscfg, stored_ssid, sizeof(stored_ssid));
        const bool psk_ok = readLine(fp_syscfg, stored_psk, sizeof(stored_psk));
        credentials_available = ssid_ok && psk_ok;
    }

    if (credentials_available)
    {
        WiFi.mode(WIFI_STA);
        WiFi.begin(stored_ssid, stored_psk);
        network_state = NETWORK_CONNECTING_STORED;
        network_state_started_ms = millis();
        outputSerial().print(F("Connecting to stored Wi-Fi: "));
        outputSerial().println(stored_ssid);
    }
    else
    {
        beginSmartConfig();
    }
}

void PLEN2::System::smart_config()
{
    service();
}

void PLEN2::System::service()
{
    const uint32_t now = millis();

    if (elapsed(now, last_network_poll_ms, NETWORK_POLL_INTERVAL_MS))
    {
        last_network_poll_ms = now;

        switch (network_state)
        {
            case NETWORK_CONNECTING_STORED:
                if (WiFi.status() == WL_CONNECTED)
                {
                    network_state = NETWORK_READY_STA;
                                    startServers();
                    outputSerial().print(F("Wi-Fi connected, IP: "));
                    outputSerial().println(WiFi.localIP());
                }
                else if (elapsed(now, network_state_started_ms, STORED_WIFI_TIMEOUT_MS))
                {
                    beginSmartConfig();
                }
                break;

            case NETWORK_SMARTCONFIG:
                if (WiFi.smartConfigDone() && (WiFi.status() == WL_CONNECTED))
                {
                    saveCurrentCredentials();
                                    network_state = NETWORK_READY_STA;
                    startServers();
                    outputSerial().println(F("SmartConfig completed"));
                }
                else if (elapsed(now, network_state_started_ms, SMARTCONFIG_TIMEOUT_MS))
                {
                    StartAp();
                }
                break;

            case NETWORK_READY_STA:
                if (WiFi.status() == WL_CONNECTED)
                {
                    startServers();
                }
                break;

            case NETWORK_READY_AP:
                startServers();
                break;

            case NETWORK_IDLE:
            default:
                break;
        }
    }

    broadcastIdentity(now);
}

void PLEN2::System::handleClient()
{
    if (servers_started)
    {
        httpServer.handleClient();
    }
}

bool PLEN2::System::tcp_available()
{
    if (servers_started && tcp_server.hasClient())
    {
        WiFiClient candidate = tcp_server.available();
        if (!serverClient || !serverClient.connected())
        {
            if (serverClient)
            {
                serverClient.stop();
            }
            serverClient = candidate;
            serverClient.setNoDelay(true);
        }
        else
        {
            candidate.stop();
        }
    }

    return serverClient && serverClient.connected() && (serverClient.available() > 0);
}

bool PLEN2::System::tcp_connected()
{
    return serverClient && serverClient.connected();
}

char PLEN2::System::tcp_read()
{
    const int value = serverClient.read();
    return (value >= 0) ? static_cast<char>(value) : '\0';
}

Stream& PLEN2::System::SystemSerial()
{
    return PLEN2_SYSTEM_SERIAL;
}

Stream& PLEN2::System::inputSerial()
{
    return PLEN2_SYSTEM_SERIAL;
}

Stream& PLEN2::System::outputSerial()
{
    return PLEN2_SYSTEM_SERIAL;
}

Stream& PLEN2::System::debugSerial()
{
    return PLEN2_SYSTEM_SERIAL;
}

void PLEN2::System::dump()
{
    outputSerial().println(F("{"));
    outputSerial().print(F("\t\"device\": \""));
    outputSerial().print(DEVICE_NAME);
    outputSerial().println(F("\","));
    outputSerial().print(F("\t\"codename\": \""));
    outputSerial().print(CODE_NAME);
    outputSerial().println(F("\","));
    outputSerial().print(F("\t\"version\": \""));
    outputSerial().print(VERSION);
    outputSerial().println(F("\""));
    outputSerial().println(F("}"));
}
