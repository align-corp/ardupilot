/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "AP_RangeFinder_ARadTek_Serial.h"

#if AP_RANGEFINDER_ALIGN_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

// distances in the frame are in cm
#define ARADTEK_OUT_OF_RANGE_ADD_CM 100

bool AP_RangeFinder_ARadTek_Serial::parse_byte(uint8_t b, uint16_t &dist_cm, uint8_t &snr)
{
    buf[buf_len++] = b;

    switch (parse_state) {

    case ParseState::WAITING_FOR_HEADER1:
        if (b == HEADER) {
            parse_state = ParseState::WAITING_FOR_HEADER2;
        } else {
            reset_parser();
        }
        break;

    case ParseState::WAITING_FOR_HEADER2:
        if (b == HEADER) {
            parse_state = ParseState::WAITING_FOR_DISTANCES;
        } else {
            reset_parser();
        }
        break;

    case ParseState::WAITING_FOR_DISTANCES:
        if (buf_len == SNR_OFS) {
            parse_state = ParseState::WAITING_FOR_SNR;
        }
        break;

    case ParseState::WAITING_FOR_SNR:
        if (buf_len == CHECKSUM_OFS) {
            parse_state = ParseState::WAITING_FOR_CHECKSUM;
        }
        break;

    case ParseState::WAITING_FOR_CHECKSUM: {
        const bool valid = b == crc_sum_of_bytes(buf, CHECKSUM_OFS);
        if (valid) {
            // nearest obstacle is first
            dist_cm = UINT16_VALUE(buf[DIST_OFS+1], buf[DIST_OFS]);
            snr = buf[SNR_OFS];
        }
        reset_parser();
        return valid;
    }
    }

    return false;
}

bool AP_RangeFinder_ARadTek_Serial::get_reading(float &reading_m)
{
    if (uart == nullptr) {
        return false;
    }

    uint32_t sum_cm = 0;
    uint32_t sum_snr = 0;
    uint16_t valid_count = 0;
    uint16_t no_target_count = 0;

    for (uint16_t n = uart->available(); n > 0; n--) {
        uint8_t b;
        if (!uart->read(b)) {
            break;
        }
        uint16_t dist_cm;
        uint8_t snr;
        if (!parse_byte(b, dist_cm, snr)) {
            continue;
        }
        // 0 in either field means no obstacle
        if (dist_cm == 0 || snr == 0) {
            no_target_count++;
        } else {
            sum_cm += dist_cm;
            sum_snr += snr;
            valid_count++;
        }
    }

    if (valid_count > 0) {
        reading_m = sum_cm * 0.01f / valid_count;
        quality_pct = sum_snr / valid_count;
        return true;
    }

    if (no_target_count > 0) {
        // nothing in view: report out of range high
        reading_m = (max_distance_cm() + ARADTEK_OUT_OF_RANGE_ADD_CM) * 0.01f;
        quality_pct = RangeFinder::SIGNAL_QUALITY_MIN;
        return true;
    }

    return false;
}

#endif  // AP_RANGEFINDER_ALIGN_ENABLED
