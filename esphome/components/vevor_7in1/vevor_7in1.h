// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Vevor 7-in-1 frame extractor from the CC1101 demodulated stream.
//
// In Hardware Packet Mode (FIFO), the CC1101 handles preamble and syncword (0xCA54)
// detection in hardware and outputs complete 21-byte packets via SPI on GDO0 assertion.
// Vevor7in1 acts as a CC1101Listener to receive decoded packets directly, without
// requiring async pulse sampling via RMT / remote_receiver.
//
// HARD RULE — NEVER INSTRUMENT THE CHIP FROM THIS FIRMWARE
//
// A second SPI device on the `cc1101` bus makes the chip mute: the chip must stay
// the only device on its bus.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/automation.h"
#include "esphome/components/cc1101/cc1101.h"

// The pulses -> frame chain and protocol definition live next to this file (`vevor_protocol.h`):
// ESPHome copies the WHOLE component folder into the build and a quoted include first searches
// the including file's folder, so no `-I` or `esphome: includes:` is needed and the component
// stays self-contained.
#include "vevor_protocol.h"

namespace esphome {
namespace vevor_7in1 {

static const char *const TAG = "vevor_7in1";

// Dedup window: two frames identical BYTE FOR BYTE within 5 s are a duplicate
// delivery (e.g. repeated burst from station), not a new measurement; beyond 5 s we republish.
static const uint32_t DUP_WINDOW_MS = 5000;

class Vevor7in1 : public Component, public cc1101::CC1101Listener {
 public:
  // The radio, so the component can re-arm it if needed.
  void set_radio(cc1101::CC1101Component *r) { this->radio_ = r; }

  // Initial pin, straight from the YAML (0 = learn). 2 is PARAM_STATION_ID in the mapping.
  void set_station_id(uint16_t id) { this->set_parameter(2, static_cast<float>(id)); }

  // Put the station filter back in learning mode: the station's ID changes at every battery change,
  // so re-learning must never require a reflash.
  void relearn_station_id() {
    this->station_id_ = 0;
    this->foreign_id_warned_ = false;
    ESP_LOGI(TAG, "station filter reset to learning mode");
  }

  // Diagnostic button: kept for entity compatibility with Home Assistant.
  void request_raw_dump() {
    ESP_LOGI(TAG, "raw dump requested (packet mode active)");
  }

  // On-demand re-arm (the "Re-apply radio config" button)
  void reapply_radio() {
    if (this->radio_ != nullptr) {
      ESP_LOGW(TAG, "radio re-arm requested from Home Assistant");
      this->radio_->reset();
    }
  }

  // Parameter getter/setter for exposed number entities (e.g. station_id)
  float get_parameter(uint8_t p) const {
    if (p == 2) return static_cast<float>(this->station_id_);
    return 0.0f;
  }

  void set_parameter(uint8_t p, float value) {
    if (p == 2) {
      // 0 is legal here and means "learn": a pinned ID is a filter.
      const float rounded = value < 0.0f ? 0.0f : value + 0.5f;
      this->station_id_ = static_cast<uint16_t>(rounded > 65535.0f ? 65535.0f : rounded);
      this->foreign_id_warned_ = false;
    }
  }

  void setup() override {
    if (this->radio_ == nullptr) {
      ESP_LOGE(TAG, "no cc1101 radio attached");
      this->mark_failed();
      return;
    }
    this->radio_->register_listener(this);
    ESP_LOGI(TAG, "Vevor 7-in-1 CC1101 packet listener registered (FIFO mode, 21 bytes)");
  }

  void dump_config() override {
    ESP_LOGCONFIG(TAG, "Vevor 7-in-1 Hardware Packet Listener:");
    ESP_LOGCONFIG(TAG, "  Station ID filter: %u (0 = learn)", (unsigned) this->station_id_);
    ESP_LOGCONFIG(TAG, "  Packets: %u, Decoded: %u, Rejected: %u, Duplicates: %u",
                  (unsigned) this->captures_, (unsigned) this->frames_,
                  (unsigned) this->rejected_, (unsigned) this->duplicates_);
  }

  void on_packet(const std::vector<uint8_t> &packet, float freq_offset, float rssi, uint8_t lqi) override;

  Trigger<std::vector<uint8_t>> *get_frame_trigger() { return &this->frame_trigger_; }
  uint32_t get_frames() const { return this->frames_; }
  uint32_t get_captures() const { return this->captures_; }
  uint32_t get_duplicates() const { return this->duplicates_; }
  // Candidates seen in the stream but REFUSED by validation: checksum, counter, header.
  uint32_t get_rejected() const { return this->rejected_; }

  // Conform reception rate, in percent: the share of the station's EMISSIONS actually decoded
  // over the last RATE_WINDOW frames (NaN while there is not enough to measure). It relies on the
  // station's counter: it advances 39 units every 20 s (measured: 1 unit = 0.513 s) and NEVER
  // skips a value.
  float get_reception_rate() const;
  // The TWO TERMS of that ratio, exposed separately so a dashboard can VERIFY it
  // rather than only display it: `decoded` = frames decoded in the window (the ones that
  // updated the measurements), `emitted` = frames the station produced over the SAME window,
  // according to its own counter. The percentage is only their ratio.
  uint32_t get_window_decoded() const;
  uint32_t get_window_emitted() const;

 protected:
  cc1101::CC1101Component *radio_{nullptr};
  Trigger<std::vector<uint8_t>> frame_trigger_;

  // Station identity filter: 0 = learn (first valid frame adopted), any other pins the ID.
  uint16_t station_id_{0};
  bool foreign_id_warned_{false};

  uint32_t captures_{0};
  uint32_t frames_{0};
  uint32_t rejected_{0};
  uint32_t duplicates_{0};

  // Deduplication of double deliveries (see DUP_WINDOW_MS).
  uint8_t last_frame_[vevor::FRAME_BYTES]{};
  uint32_t last_frame_ms_{0};
  bool has_last_frame_{false};

  // Sliding window of the reception rate: the station's counter and the arrival time of every
  // decoded frame. 30 frames = 10 minutes: enough to smooth, short enough to react.
  static constexpr size_t RATE_WINDOW = 30;
  uint8_t window_counters_[RATE_WINDOW]{};
  uint32_t window_times_[RATE_WINDOW]{};
  size_t window_count_{0};
  size_t window_head_{0};
  void update_rate_window_(uint8_t counter);
  // One single place computes the ratio; the public accessors lean on it.
  void compute_rate_window_(uint32_t &decoded, uint32_t &emitted) const;
};

}  // namespace vevor_7in1
}  // namespace esphome
