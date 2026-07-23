/*
    ViVi Firmware 2.1 Industrial
    Parser utilities. Original PLEN2 code released under the MIT License.
*/
#include <Arduino.h>
#include <ctype.h>
#include <string.h>

#include "Parser.h"

namespace Utility
{

AbstractParser::AbstractParser()
    : m_index(-1)
{
}

AbstractParser::~AbstractParser()
{
}

const char& AbstractParser::index()
{
    return m_index;
}

NilParser::NilParser()
{
    m_index = 0;
}

NilParser::~NilParser()
{
}

bool NilParser::parse(const char* input)
{
    (void)input;
    return true;
}

CharGroupParser::CharGroupParser(const char* accept_chars)
    : m_accept_chars(accept_chars)
{
}

CharGroupParser::~CharGroupParser()
{
}

bool CharGroupParser::parse(const char* input)
{
    if ((input == nullptr) || (input[0] == '\0'))
    {
        m_index = -1;
        return false;
    }

    uint8_t index = 0;
    while (m_accept_chars[index] != '\0')
    {
        if (m_accept_chars[index] == input[0])
        {
            m_index = static_cast<char>(index);
            return true;
        }
        ++index;
    }

    m_index = -1;
    return false;
}

/*
    The accepted strings are stored as a fixed-width packed table in PROGMEM.
    Example for two-character commands:
        const char table[][3] PROGMEM = { "AA", "BB", "CC" };
*/
StringGroupParser::StringGroupParser(
    const char* accept_strs,
    const unsigned char size,
    const unsigned char stride
)
    : m_accept_strs(accept_strs)
    , m_size(size)
    , m_stride(stride)
{
}

StringGroupParser::~StringGroupParser()
{
}

bool StringGroupParser::parse(const char* input)
{
    if ((input == nullptr) || (m_size == 0) || (m_stride < 2))
    {
        m_index = -1;
        return false;
    }

    const size_t expected_length = static_cast<size_t>(m_stride - 1);
    if (strlen(input) != expected_length)
    {
        m_index = -1;
        return false;
    }

    int begin = 0;
    int end = static_cast<int>(m_size) - 1;

    while (begin <= end)
    {
        const int middle = begin + ((end - begin) / 2);
        const char* entry = m_accept_strs + (middle * m_stride);
        int result = 0;

        for (unsigned char index = 0; index < (m_stride - 1); ++index)
        {
            const unsigned char actual = static_cast<unsigned char>(input[index]);
            const unsigned char expected = static_cast<unsigned char>(pgm_read_byte(entry + index));
            const int actual_lower = tolower(actual);
            const int expected_lower = tolower(expected);

            if (actual_lower < expected_lower)
            {
                result = -1;
                break;
            }
            if (actual_lower > expected_lower)
            {
                result = 1;
                break;
            }
        }

        if (result == 0)
        {
            m_index = static_cast<char>(middle);
            return true;
        }

        if (result > 0)
        {
            begin = middle + 1;
        }
        else
        {
            end = middle - 1;
        }
    }

    m_index = -1;
    return false;
}

HexStringParser::HexStringParser()
{
}

HexStringParser::~HexStringParser()
{
}

bool HexStringParser::parse(const char* input)
{
    if ((input == nullptr) || (*input == '\0'))
    {
        m_index = -1;
        return false;
    }

    do
    {
        if (isxdigit(static_cast<unsigned char>(*input++)) == 0)
        {
            m_index = -1;
            return false;
        }
    } while (*input != '\0');

    m_index = 0;
    return true;
}

unsigned int hexbytes2uint(const char* bytes, unsigned char size)
{
    unsigned int result = 0;

    for (unsigned char index = 0; index < size; ++index)
    {
        unsigned int value = static_cast<unsigned char>(bytes[index]);

        if ((value >= 'a') && (value <= 'f'))
        {
            value -= ('a' - 10);
        }
        else if ((value >= 'A') && (value <= 'F'))
        {
            value -= ('A' - 10);
        }
        else
        {
            value -= '0';
        }

        result = static_cast<unsigned int>((result << 4) | value);
    }

    return result;
}

int hexbytes2int(const char* bytes, unsigned char size)
{
    if ((bytes == nullptr) || (size == 0))
    {
        return 0;
    }

    const unsigned int value = hexbytes2uint(bytes, size);
    const unsigned int bit_count = static_cast<unsigned int>(size) * 4U;
    const unsigned int int_bits = static_cast<unsigned int>(sizeof(int) * 8U);

    if (bit_count >= int_bits)
    {
        return static_cast<int>(value);
    }

    const unsigned int sign_mask = 1U << (bit_count - 1U);
    if ((value & sign_mask) == 0)
    {
        return static_cast<int>(value);
    }

    const unsigned int extension_mask = ~0U << bit_count;
    return static_cast<int>(value | extension_mask);
}

} // namespace Utility
