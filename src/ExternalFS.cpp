/*
    ViVi Firmware 2.1 Industrial
    Safer SPIFFS file handling with bounded writes and no unused stack buffers.
*/
#include <Arduino.h>
#include <FS.h>

#include "ExternalFs.h"
#include "System.h"
#include "Profiler.h"

File fp_motion;
File fp_config;
File fp_syscfg;

namespace
{
bool ensureFileSize(const char* path, size_t required_size)
{
    if (SPIFFS.exists(path))
    {
        File existing = SPIFFS.open(path, "r");
        const bool valid = existing && (existing.size() >= required_size);
        existing.close();
        if (valid)
        {
            return true;
        }
    }

    File file = SPIFFS.open(path, "w+");
    if (!file)
    {
        return false;
    }

    uint8_t zero_buffer[256] = {0};
    size_t written = 0;
    uint8_t yield_counter = 0;

    while (written < required_size)
    {
        const size_t remaining = required_size - written;
        const size_t block = (remaining < sizeof(zero_buffer)) ? remaining : sizeof(zero_buffer);
        if (file.write(zero_buffer, block) != block)
        {
            file.close();
            return false;
        }

        written += block;
        if (++yield_counter >= 8)
        {
            yield_counter = 0;
            yield();
        }
    }

    file.flush();
    file.close();
    return true;
}
}

void PLEN2::ExternalFs::init()
{
    const bool mounted = SPIFFS.begin();
#if DEBUG
    System::debugSerial().print(F("SPIFFS mounted: "));
    System::debugSerial().println(mounted ? F("yes") : F("no"));
#endif

    if (!mounted)
    {
        System::outputSerial().println(F("SPIFFS mount failed"));
        return;
    }

    const bool motion_ok = ensureFileSize(MOTION_FILE, MOTION_FILE_SIZE);
    const bool config_ok = ensureFileSize(CONFIG_FILE, CONFIG_FILE_SIZE);
    const bool syscfg_ok = ensureFileSize(SYSCFG_FILE, SYSCFG_FILE_SIZE);

    if (!(motion_ok && config_ok && syscfg_ok))
    {
        System::outputSerial().println(F("SPIFFS initialization failed"));
        return;
    }

    fp_motion = SPIFFS.open(MOTION_FILE, "r+");
    fp_config = SPIFFS.open(CONFIG_FILE, "r+");
    fp_syscfg = SPIFFS.open(SYSCFG_FILE, "r+");
}

void PLEN2::ExternalFs::de_init()
{
    if (fp_motion) fp_motion.close();
    if (fp_config) fp_config.close();
    if (fp_syscfg) fp_syscfg.close();
}

int PLEN2::ExternalFs::read(
    unsigned int start_addr,
    unsigned int size,
    unsigned char data[],
    File& fp
)
{
    if (!fp || (data == nullptr) || !fp.seek(start_addr, SeekSet))
    {
        return -1;
    }

    return static_cast<int>(fp.read(data, size));
}

int PLEN2::ExternalFs::write(
    unsigned int start_addr,
    unsigned int size,
    const unsigned char data[],
    File& fp
)
{
    if (!fp || (data == nullptr) || !fp.seek(start_addr, SeekSet))
    {
        return -1;
    }

    const size_t write_size = fp.write(data, size);
    fp.flush();
    return (write_size == size) ? static_cast<int>(write_size) : -1;
}

int PLEN2::ExternalFs::readByte(unsigned int start_addr, File& fp)
{
    if (!fp || !fp.seek(start_addr, SeekSet))
    {
        return -1;
    }
    return fp.read();
}

int PLEN2::ExternalFs::writeByte(unsigned int start_addr, unsigned char data, File& fp)
{
    if (!fp || !fp.seek(start_addr, SeekSet))
    {
        return -1;
    }

    const size_t write_size = fp.write(data);
    fp.flush();
    return (write_size == 1) ? 1 : -1;
}

int PLEN2::ExternalFs::readSlot(
    unsigned int slot,
    unsigned char data[],
    unsigned char read_size,
    File& fp
)
{
#if DEBUG
    volatile Utility::Profiler p(F("ExternalFs::readSlot()"));
#endif

    if ((static_cast<unsigned long>(slot) >= SLOT_END()) || (read_size > SLOT_SIZE()) || !fp || (data == nullptr))
    {
        return -1;
    }

    const unsigned int data_address = slot * CHUNK_SIZE();
    if (!fp.seek(data_address, SeekSet))
    {
        return -1;
    }

    return static_cast<int>(fp.read(data, read_size));
}

int PLEN2::ExternalFs::writeSlot(
    unsigned int slot,
    const unsigned char data[],
    unsigned char write_size,
    File& fp
)
{
#if DEBUG
    volatile Utility::Profiler p(F("ExternalFs::writeSlot()"));
#endif

    if ((static_cast<unsigned long>(slot) >= SLOT_END()) || (write_size > SLOT_SIZE()) || !fp || (data == nullptr))
    {
        return -1;
    }

    const unsigned int data_address = slot * CHUNK_SIZE();
    if (!fp.seek(data_address, SeekSet))
    {
        return -1;
    }

    const size_t actual = fp.write(data, write_size);
    fp.flush();
    return (actual == write_size) ? 0 : -1;
}
