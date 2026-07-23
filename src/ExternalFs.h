/*
    ViVi Firmware 2.1 Industrial
    SPIFFS storage abstraction. Original PLEN2 code released under MIT.
*/
#ifndef PLEN2_EXTERNAL_FS_H
#define PLEN2_EXTERNAL_FS_H

#include <FS.h>
#include <stdint.h>

#define MOTION_FILE "/motion.bin"
#define MOTION_FILE_SIZE 0x40000L
#define CONFIG_FILE "/joint_cfg.bin"
#define CONFIG_FILE_SIZE 0x1000L
#define SYSCFG_FILE "/sys_cfg.bin"
#define SYSCFG_FILE_SIZE 0x1000L

namespace PLEN2
{
class ExternalFs;
}

class PLEN2::ExternalFs
{
private:
    inline static long SIZE() { return MOTION_FILE_SIZE; }

public:
    enum : uint8_t
    {
        CHUNK_SIZE_BYTES = 32,
        SLOT_SIZE_BYTES = 30
    };

    inline static int CHUNK_SIZE() { return CHUNK_SIZE_BYTES; }
    inline static int SLOT_SIZE() { return SLOT_SIZE_BYTES; }
    inline static int SLOT_BEGIN() { return 0; }
    inline static unsigned long SLOT_END() { return SIZE() / CHUNK_SIZE(); }

    static void init();
    static void de_init();

    static int read(unsigned int start_addr, unsigned int size, unsigned char data[], File& fp);
    static int write(unsigned int start_addr, unsigned int size, const unsigned char data[], File& fp);
    static int readByte(unsigned int start_addr, File& fp);
    static int writeByte(unsigned int start_addr, unsigned char data, File& fp);

    static int readSlot(unsigned int slot, unsigned char data[], unsigned char read_size, File& fp);
    static int writeSlot(unsigned int slot, const unsigned char data[], unsigned char write_size, File& fp);
};

#endif
