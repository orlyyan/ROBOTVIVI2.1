/*
    ViVi Firmware 2.1 Industrial
    Non-blocking motion interpolation with validated storage reads.
    Original PLEN2 code released under the MIT License.
*/
#include <Arduino.h>

#include "System.h"
#include "ExternalFs.h"
#include "JointController.h"
#include "Motion.h"
#include "MotionController.h"
#include "Profiler.h"

namespace
{
    enum { PRECISION = 16 };
    const long FIXED_SCALE = (1L << PRECISION);

    inline long fixed_cast(const int value)
    {
        return static_cast<long>(value) * FIXED_SCALE;
    }

    inline int unfixed_cast(const long value)
    {
        return static_cast<int>(value / FIXED_SCALE);
    }
}

PLEN2::MotionController::MotionController(JointController& joint_ctrl)
    : m_joint_ctrl_ptr(&joint_ctrl)
    , m_transition_count(0)
    , m_playing(false)
    , m_frame_current_ptr(m_buffer)
    , m_frame_next_ptr(m_buffer + 1)
{
    m_header.init();
    m_frame_current_ptr->index = 0;
    m_frame_current_ptr->transition_time_ms = Motion::Frame::UPDATE_INTERVAL_MS;
    for (uint8_t joint_id = 0; joint_id < JointController::SUM; ++joint_id)
    {
        m_frame_current_ptr->joint_angle[joint_id] = 0;
        m_current_fixed_points[joint_id] = 0;
        m_diff_fixed_points[joint_id] = 0;
    }
}

bool PLEN2::MotionController::playing()
{
    return m_playing;
}

bool PLEN2::MotionController::frameUpdatable()
{
    return m_joint_ctrl_ptr->m_1cycle_finished;
}

bool PLEN2::MotionController::updatingFinished()
{
    return m_transition_count == 0;
}

bool PLEN2::MotionController::nextFrameLoadable()
{
    if (!m_playing || (m_header.frame_length < Motion::Header::FRAMELENGTH_MIN))
    {
        return false;
    }

    if (m_header.use_loop || m_header.use_jump)
    {
        return true;
    }

    return ((m_frame_next_ptr->index + 1U) < m_header.frame_length);
}

void PLEN2::MotionController::play(unsigned char slot)
{
    if (playing() || (slot >= Motion::SLOT_END))
    {
        return;
    }

    m_header.init();
    m_header.slot = slot;
    if (!m_header.get() ||
        (m_header.frame_length < Motion::Header::FRAMELENGTH_MIN) ||
        (m_header.frame_length > Motion::Header::FRAMELENGTH_MAX))
    {
        return;
    }

    // Every motion starts from neutral frame differences, matching the original format.
    m_frame_current_ptr = m_buffer;
    m_frame_next_ptr = m_buffer + 1;
    m_frame_current_ptr->index = 0;
    for (uint8_t joint_id = 0; joint_id < JointController::SUM; ++joint_id)
    {
        m_frame_current_ptr->joint_angle[joint_id] = 0;
    }

    if (!m_setupFrame(0))
    {
        return;
    }

    m_playing = true;
}

void PLEN2::MotionController::willStop()
{
    m_header.use_loop = 0;
    m_header.use_jump = 0;
}

void PLEN2::MotionController::stop()
{
    if (!m_playing)
    {
        m_transition_count = 0;
        return;
    }

    m_playing = false;
    m_transition_count = 0;
    m_bufferingFrame(); // Final target becomes the current frame.
}

void PLEN2::MotionController::updateFrame()
{
    if (!m_playing || (m_transition_count == 0))
    {
        m_joint_ctrl_ptr->m_1cycle_finished = false;
        return;
    }

    const bool final_step = (m_transition_count == 1);
    --m_transition_count;

    for (uint8_t joint_id = 0; joint_id < JointController::SUM; ++joint_id)
    {
        int angle_diff = 0;
        if (final_step)
        {
            angle_diff = m_frame_next_ptr->joint_angle[joint_id];
            m_current_fixed_points[joint_id] = fixed_cast(angle_diff);
        }
        else
        {
            m_current_fixed_points[joint_id] += m_diff_fixed_points[joint_id];
            angle_diff = unfixed_cast(m_current_fixed_points[joint_id]);
        }
        m_joint_ctrl_ptr->setAngleDiff(joint_id, angle_diff);
    }

    m_joint_ctrl_ptr->m_1cycle_finished = false;
}

bool PLEN2::MotionController::m_setupFrame(unsigned char index)
{
    if ((index >= m_header.frame_length) || (index >= Motion::Frame::FRAME_END))
    {
        return false;
    }

    m_frame_next_ptr->index = index;
    if (!m_frame_next_ptr->get(m_header.slot))
    {
        return false;
    }

    const uint32_t interval = Motion::Frame::UPDATE_INTERVAL_MS;
    const uint32_t transition = m_frame_next_ptr->transition_time_ms;
    uint32_t steps = (transition + interval - 1U) / interval;
    if (steps == 0)
    {
        steps = 1;
    }
    if (steps > 0xFFFFU)
    {
        steps = 0xFFFFU;
    }
    m_transition_count = static_cast<uint16_t>(steps);

    for (uint8_t joint_id = 0; joint_id < JointController::SUM; ++joint_id)
    {
        m_current_fixed_points[joint_id] = fixed_cast(m_frame_current_ptr->joint_angle[joint_id]);
        m_diff_fixed_points[joint_id] =
            fixed_cast(m_frame_next_ptr->joint_angle[joint_id]) - m_current_fixed_points[joint_id];
        m_diff_fixed_points[joint_id] /= static_cast<long>(m_transition_count);
    }

    return true;
}

void PLEN2::MotionController::m_bufferingFrame()
{
    Motion::Frame* frame_ptr_temp = m_frame_current_ptr;
    m_frame_current_ptr = m_frame_next_ptr;
    m_frame_next_ptr = frame_ptr_temp;
}

void PLEN2::MotionController::loadNextFrame()
{
    if (!m_playing)
    {
        return;
    }

    m_bufferingFrame();
    const unsigned char index_now = m_frame_current_ptr->index;

    if (m_header.use_loop && (index_now >= m_header.loop_end))
    {
        if (!m_setupFrame(m_header.loop_begin))
        {
            m_playing = false;
            m_transition_count = 0;
            return;
        }

        if (m_header.loop_count != 255)
        {
            --m_header.loop_count;
        }
        if (m_header.loop_count == 0)
        {
            m_header.use_loop = 0;
        }
        return;
    }

    if (!m_header.use_loop && m_header.use_jump &&
        (index_now >= (m_header.frame_length - 1U)))
    {
        const uint8_t jump_slot = m_header.jump_slot;
        m_header.init();
        m_header.slot = jump_slot;
        if (!m_header.get() ||
            (m_header.frame_length < Motion::Header::FRAMELENGTH_MIN) ||
            (m_header.frame_length > Motion::Header::FRAMELENGTH_MAX) ||
            !m_setupFrame(0))
        {
            m_playing = false;
            m_transition_count = 0;
        }
        return;
    }

    if (!m_setupFrame(static_cast<unsigned char>(index_now + 1U)))
    {
        m_playing = false;
        m_transition_count = 0;
    }
}

void PLEN2::MotionController::dump(unsigned char slot)
{
	#if DEBUG
		volatile Utility::Profiler p(F("MotionController::dump()"));
	#endif

	if (slot >= Motion::SLOT_END)
	{
		#if DEBUG
			System::debugSerial().print(F(">>> bad argment : slot = "));
			System::debugSerial().println(static_cast<int>(slot));
		#endif

		return;
	}


	Motion::Header header;
	header.init();
	header.slot = slot;
	if (!header.get() ||
		(header.frame_length < Motion::Header::FRAMELENGTH_MIN) ||
		(header.frame_length > Motion::Header::FRAMELENGTH_MAX))
	{
		System::outputSerial().println(F("{\"error\":\"motion read failed\"}"));
		return;
	}

	System::outputSerial().println(F("{"));

	System::outputSerial().print(F("\t\"slot\": "));
	System::outputSerial().print(static_cast<int>(header.slot));
	System::outputSerial().println(F(","));

	header.name[Motion::Header::NAME_LENGTH - 1] = '\0'; // sanity check.
	System::outputSerial().print(F("\t\"name\": \""));
	System::outputSerial().print(header.name);
	System::outputSerial().println(F("\","));

	System::outputSerial().print(F("\t\"frame_length\": \""));
	System::outputSerial().print(header.frame_length);
	System::outputSerial().println(F("\","));

	System::outputSerial().println(F("\t\"codes\": ["));

	if (header.use_loop)
	{
		System::outputSerial().println(F("\t\t{"));

		System::outputSerial().println(F("\t\t\t\"func\": \"loop\","));

		System::outputSerial().print(F("\t\t\t\"args\": ["));

		System::outputSerial().print(static_cast<int>(header.loop_begin));
		System::outputSerial().print(F(", "));

		System::outputSerial().print(static_cast<int>(header.loop_end));
		System::outputSerial().print(F(", "));

		System::outputSerial().print(static_cast<int>(header.loop_count));

		System::outputSerial().println(F("]"));

		System::outputSerial().print(F("\t\t}"));

		if (header.use_jump)
		{
			System::outputSerial().print(F(","));
		}

		System::outputSerial().println();
	}

	if (header.use_jump == 1)
	{
		System::outputSerial().println(F("\t\t{"));

		System::outputSerial().println(F("\t\t\t\"func\": \"jump\","));

		System::outputSerial().print(F("\t\t\t\"args\": ["));

		System::outputSerial().print(static_cast<int>(header.jump_slot));

		System::outputSerial().println(F("]"));

		System::outputSerial().println(F("\t\t}"));
	}

	System::outputSerial().println(F("\t],"));

	System::outputSerial().println(F("\t\"frames\": ["));

	Motion::Frame frame;

	for (char frame_index = 0; frame_index < header.frame_length; frame_index++)
	{
		frame.index = frame_index;
		if (!frame.get(header.slot))
		{
			System::outputSerial().println(F("\t\t{\"error\":\"frame read failed\"}"));
			break;
		}

		System::outputSerial().println(F("\t\t{"));

		System::outputSerial().print(F("\t\t\t\"transition_time_ms\": "));
		System::outputSerial().print(frame.transition_time_ms);
		System::outputSerial().println(F(","));

		System::outputSerial().println(F("\t\t\t\"outputs\": ["));

		for (int device_index = 0; device_index < JointController::SUM; device_index++)
		{
			System::outputSerial().println(F("\t\t\t\t{"));

			System::outputSerial().print(F("\t\t\t\t\t\"device\": "));
			System::outputSerial().print(device_index);
			System::outputSerial().println(F(","));

			System::outputSerial().print(F("\t\t\t\t\t\"value\": "));
			System::outputSerial().println(frame.joint_angle[device_index]);

			if ((device_index + 1) == JointController::SUM)
			{
				System::outputSerial().println(F("\t\t\t\t}"));
			}
			else
			{
				System::outputSerial().println(F("\t\t\t\t},"));
			}
		}

		System::outputSerial().println(F("\t\t\t]"));

		System::outputSerial().print(F("\t\t}"));

		if ((frame_index + 1) == header.frame_length)
		{
			System::outputSerial().println();
		}
		else
		{
			System::outputSerial().println(F(","));
		}
	}

	System::outputSerial().println(F("\t]"));

	System::outputSerial().println(F("}"));
}
