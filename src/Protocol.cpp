/*
    ViVi Firmware 2.1 Industrial
    PLEN2 protocol parser with command tables in PROGMEM.
    Original PLEN2 code released under the MIT License.
*/
#include <Arduino.h>

#include "Parser.h"
#include "Protocol.h"
#include "System.h"
#include "Profiler.h"

namespace
{
namespace Shared
{
    const char CONTROLLER_SYMBOLS[][3] PROGMEM = {
        "AD", "AN", "HP", "MP", "MS", "PM", "SM"
    };
    const uint8_t CONTROLLER_ARGUMENT_LENGTHS[] PROGMEM = {
        5, 5, 0, 2, 0, 2, 0
    };

    const char INTERPRETER_SYMBOLS[][3] PROGMEM = {
        "PO", "PU", "RI"
    };
    const uint8_t INTERPRETER_ARGUMENT_LENGTHS[] PROGMEM = {
        0, 4, 0
    };

    const char SETTER_SYMBOLS[][3] PROGMEM = {
        "HO", "IN", "JS", "MA", "MF", "MH", "MI"
    };
    const uint8_t SETTER_ARGUMENT_LENGTHS[] PROGMEM = {
        5, 0, 0, 5, 104, 30, 5
    };

    const char GETTER_SYMBOLS[][3] PROGMEM = {
        "JS", "MO", "VI"
    };
    const uint8_t GETTER_ARGUMENT_LENGTHS[] PROGMEM = {
        0, 2, 0
    };

    enum : uint8_t
    {
        CONTROLLER_SYMBOL_COUNT = sizeof(CONTROLLER_SYMBOLS) / sizeof(CONTROLLER_SYMBOLS[0]),
        INTERPRETER_SYMBOL_COUNT = sizeof(INTERPRETER_SYMBOLS) / sizeof(INTERPRETER_SYMBOLS[0]),
        SETTER_SYMBOL_COUNT = sizeof(SETTER_SYMBOLS) / sizeof(SETTER_SYMBOLS[0]),
        GETTER_SYMBOL_COUNT = sizeof(GETTER_SYMBOLS) / sizeof(GETTER_SYMBOLS[0])
    };

    Utility::StringGroupParser controller_parser(
        reinterpret_cast<const char*>(CONTROLLER_SYMBOLS),
        CONTROLLER_SYMBOL_COUNT,
        sizeof(CONTROLLER_SYMBOLS[0])
    );

    Utility::StringGroupParser interpreter_parser(
        reinterpret_cast<const char*>(INTERPRETER_SYMBOLS),
        INTERPRETER_SYMBOL_COUNT,
        sizeof(INTERPRETER_SYMBOLS[0])
    );

    Utility::StringGroupParser setter_parser(
        reinterpret_cast<const char*>(SETTER_SYMBOLS),
        SETTER_SYMBOL_COUNT,
        sizeof(SETTER_SYMBOLS[0])
    );

    Utility::StringGroupParser getter_parser(
        reinterpret_cast<const char*>(GETTER_SYMBOLS),
        GETTER_SYMBOL_COUNT,
        sizeof(GETTER_SYMBOLS[0])
    );

    Utility::CharGroupParser header_parser("$#><");

    Utility::AbstractParser* command_parser[] = {
        &controller_parser,
        &interpreter_parser,
        &setter_parser,
        &getter_parser
    };

    Utility::HexStringParser args_parser;
    Utility::NilParser nil_parser;

    uint8_t commandCount(const uint8_t header_id)
    {
        switch (header_id)
        {
            case 0: return CONTROLLER_SYMBOL_COUNT;
            case 1: return INTERPRETER_SYMBOL_COUNT;
            case 2: return SETTER_SYMBOL_COUNT;
            case 3: return GETTER_SYMBOL_COUNT;
            default: return 0;
        }
    }

    uint8_t argumentLength(const uint8_t header_id, const uint8_t command_id)
    {
        if (command_id >= commandCount(header_id))
        {
            return 0;
        }

        switch (header_id)
        {
            case 0: return pgm_read_byte(CONTROLLER_ARGUMENT_LENGTHS + command_id);
            case 1: return pgm_read_byte(INTERPRETER_ARGUMENT_LENGTHS + command_id);
            case 2: return pgm_read_byte(SETTER_ARGUMENT_LENGTHS + command_id);
            case 3: return pgm_read_byte(GETTER_ARGUMENT_LENGTHS + command_id);
            default: return 0;
        }
    }
}
}

void PLEN2::Protocol::m_abort()
{
#if DEBUG
    volatile Utility::Profiler p(F("Protocol::m_abort()"));
#endif

    m_store_length = 1;
    m_state = READY;
    m_installing = false;
    m_buffer.position = 0;
    m_buffer.data[0] = '\0';
}

PLEN2::Protocol::Protocol()
    : m_state(READY)
    , m_store_length(1)
    , m_installing(false)
{
    m_parser[HEADER_INCOMING] = &Shared::header_parser;
    m_parser[COMMAND_INCOMING] = Shared::command_parser[0];
    m_parser[ARGUMENTS_INCOMING] = &Shared::args_parser;
}

void PLEN2::Protocol::readByte(char byte)
{
#if DEBUG
    volatile Utility::Profiler p(F("Protocol::readByte()"));
#endif

    if (m_buffer.position >= (Buffer::LENGTH - 1))
    {
        m_abort();
        return;
    }

    m_buffer.data[m_buffer.position++] = byte;
    m_buffer.data[m_buffer.position] = '\0';
}

bool PLEN2::Protocol::accept()
{
#if DEBUG
    volatile Utility::Profiler p(F("Protocol::accept()"));
#endif

    if (m_buffer.position < m_store_length)
    {
        return false;
    }

    if (!m_parser[m_state]->parse(m_buffer.data))
    {
        m_abort();
        return false;
    }

    return true;
}

void PLEN2::Protocol::transitState()
{
#if DEBUG
    volatile Utility::Profiler p(F("Protocol::transitState()"));
#endif

    beforeHook();

    switch (m_state)
    {
        case HEADER_INCOMING:
        {
            const int header_id = m_parser[HEADER_INCOMING]->index();
            if ((header_id < 0) || (header_id >= 4))
            {
                m_abort();
                return;
            }

            m_state = COMMAND_INCOMING;
            m_parser[COMMAND_INCOMING] = Shared::command_parser[header_id];
            m_store_length = 2;
            break;
        }

        case COMMAND_INCOMING:
        {
            m_state = ARGUMENTS_INCOMING;

            if (m_parser[HEADER_INCOMING]->index() == 2)
            {
                if (m_parser[COMMAND_INCOMING]->index() == 1)
                {
                    m_parser[COMMAND_INCOMING]->parse("MH");
                    m_installing = true;
                }

                if (m_parser[COMMAND_INCOMING]->index() == 5)
                {
                    m_parser[ARGUMENTS_INCOMING] = &Shared::nil_parser;
                }
            }

            const int header_id = m_parser[HEADER_INCOMING]->index();
            const int command_id = m_parser[COMMAND_INCOMING]->index();
            if ((header_id < 0) || (command_id < 0))
            {
                m_abort();
                return;
            }

            m_store_length = Shared::argumentLength(
                static_cast<uint8_t>(header_id),
                static_cast<uint8_t>(command_id)
            );

            if (m_store_length == 0)
            {
                m_state = READY;
                m_store_length = 1;
            }
            break;
        }

        case ARGUMENTS_INCOMING:
        {
            m_state = READY;
            m_parser[ARGUMENTS_INCOMING] = &Shared::args_parser;
            m_store_length = 1;
            break;
        }

        default:
        {
#if DEBUG
            System::debugSerial().println(F(">>> error: undefined protocol state."));
#endif
            m_abort();
            return;
        }
    }

    m_buffer.position = 0;
    m_buffer.data[0] = '\0';
    afterHook();
}

void PLEN2::Protocol::beforeHook()
{
#if DEBUG
    volatile Utility::Profiler p(F("Protocol::beforeHook()"));
#endif
}

void PLEN2::Protocol::afterHook()
{
#if DEBUG
    volatile Utility::Profiler p(F("Protocol::afterHook()"));
#endif
}
