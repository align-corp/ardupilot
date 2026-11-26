#pragma once

#include "AP_RangeFinder_config.h"

#if AP_RANGEFINDER_ALIGN_ENABLED

#include "AP_RangeFinder.h"
#include "AP_RangeFinder_Backend_Serial.h"

/*
  ARadTek radar (e.g. on the MT40), UART output. Each 18 byte frame is:
    0xFF 0xFF
    5 x uint16 LE distance, nearest obstacle first, 0 = no obstacle
    5 x uint8 SNR, 0 = no obstacle
    checksum = sum of the first 17 bytes & 0xFF
  Only the nearest obstacle is used, its SNR gives the signal quality.
 */
class AP_RangeFinder_ARadTek_Serial : public AP_RangeFinder_Backend_Serial
{

public:
    static AP_RangeFinder_Backend_Serial *create(
            RangeFinder::RangeFinder_State &_state,
            AP_RangeFinder_Params &_params) {
        return new AP_RangeFinder_ARadTek_Serial(_state, _params);
    }

protected:

    MAV_DISTANCE_SENSOR _get_mav_distance_sensor_type() const override {
        return MAV_DISTANCE_SENSOR_RADAR;
    }

private:
    using AP_RangeFinder_Backend_Serial::AP_RangeFinder_Backend_Serial;

    // distance returned in reading_m
    bool get_reading(float &reading_m) override;
    uint16_t read_timeout_ms() const override { return 500; }

    int8_t get_signal_quality_pct() const override { return quality_pct; }

    // feed one byte to the parser. Returns true when a frame with a good
    // checksum completes, with the nearest obstacle's distance and SNR
    bool parse_byte(uint8_t b, uint16_t &dist_cm, uint8_t &snr);

    void reset_parser() {
        parse_state = ParseState::WAITING_FOR_HEADER1;
        buf_len = 0;
    }

    static constexpr uint8_t HEADER = 0xFF;
    static constexpr uint8_t NUM_OBSTACLES = 5;

    // frame layout
    static constexpr uint8_t DIST_OFS = 2;
    static constexpr uint8_t SNR_OFS = DIST_OFS + 2*NUM_OBSTACLES;
    static constexpr uint8_t CHECKSUM_OFS = SNR_OFS + NUM_OBSTACLES;
    static constexpr uint8_t FRAME_LEN = CHECKSUM_OFS + 1;

    enum class ParseState : uint8_t {
        WAITING_FOR_HEADER1,
        WAITING_FOR_HEADER2,
        WAITING_FOR_DISTANCES,
        WAITING_FOR_SNR,
        WAITING_FOR_CHECKSUM,
    };

    ParseState parse_state = ParseState::WAITING_FOR_HEADER1;
    uint8_t buf[FRAME_LEN];
    uint8_t buf_len = 0;
    int8_t quality_pct = RangeFinder::SIGNAL_QUALITY_UNKNOWN;
};

#endif  // AP_RANGEFINDER_ALIGN_ENABLED
