// SPDX-License-Identifier: GPL-3.0-or-later
#include "vevor_7in1.h"

// This file holds the CC1101 packet listener handling, frame deduplication,
// station ID filtering, reception rate tracking and ESPHome event dispatching.
// Protocol validation and field decoding live in vevor_protocol.h.

namespace esphome {
namespace vevor_7in1 {

void Vevor7in1::on_packet(const std::vector<uint8_t> &packet, float freq_offset, float rssi, uint8_t lqi) {
  this->captures_++;

  if (packet.size() != vevor::FRAME_BYTES) {
    this->rejected_++;
    ESP_LOGW(TAG, "invalid packet size (%u bytes, expected %u)",
             (unsigned) packet.size(), (unsigned) vevor::FRAME_BYTES);
    return;
  }

  const uint8_t *raw = packet.data();

  vevor::Frame f;
  const char *reason = "size";
  if (!vevor::decode(raw, f, &reason)) {
    this->rejected_++;
    std::string hex = vevor::hex_bytes(raw, packet.size());
    ESP_LOGW(TAG, "V7IN1 ANOMALY decode failed (%s) raw=%s (RSSI=%.1f dBm, LQI=%u)",
             reason, hex.c_str(), rssi, (unsigned) lqi);
    return;
  }

  // Deduplication: two identical frames within DUP_WINDOW_MS are treated as duplicate burst delivery
  if (this->has_last_frame_ && (uint32_t) (millis() - this->last_frame_ms_) < DUP_WINDOW_MS &&
      memcmp(this->last_frame_, raw, vevor::FRAME_BYTES) == 0) {
    this->duplicates_++;
    ESP_LOGD(TAG, "duplicate ignored (same frame as previous, %u ms earlier)",
             (unsigned) (millis() - this->last_frame_ms_));
    return;
  }
  memcpy(this->last_frame_, raw, vevor::FRAME_BYTES);
  this->last_frame_ms_ = millis();
  this->has_last_frame_ = true;

  // Station ID filter. 0 = learn: the first valid frame is adopted and logged. Any other
  // value PINS a station: every other ID is dropped, keeping neighbour stations out.
  const uint16_t frame_id = f.id;
  if (this->station_id_ == 0) {
    this->station_id_ = frame_id;
    ESP_LOGI(TAG, "station ID learned: %u (0x%04x) — it changes with the batteries",
             (unsigned) frame_id, (unsigned) frame_id);
  } else if (frame_id != this->station_id_) {
    if (!this->foreign_id_warned_) {
      this->foreign_id_warned_ = true;
      ESP_LOGW(TAG, "station: frame from ANOTHER station (ID %u expected, %u received) — ignored; "
                    "set the \"Station ID (0 = learn)\" number to 0 to learn it again",
               (unsigned) this->station_id_, (unsigned) frame_id);
    }
    return;
  }

  this->frames_++;
  this->update_rate_window_(f.tx_counter);

  std::string json = vevor::to_json(f);
  ESP_LOGI(TAG, "V7IN1 OK %s (RSSI=%.1f dBm, LQI=%u)", json.c_str(), rssi, (unsigned) lqi);

  // Hand the raw payload back to the YAML automation / sensor publishers
  this->frame_trigger_.trigger(packet);
}

// -------------------------------------------------------------------------------------------
// Conform reception rate. The station's counter is the only reliable judge
// of how many emissions have gone by: it advances 39 units every 20 s and never skips a
// value (589 frames verified, including eight hours of reception outage).
// -------------------------------------------------------------------------------------------
void Vevor7in1::update_rate_window_(uint8_t counter) {
  this->window_counters_[this->window_head_] = counter;
  this->window_times_[this->window_head_] = millis();
  this->window_head_ = (this->window_head_ + 1) % RATE_WINDOW;
  if (this->window_count_ < RATE_WINDOW) {
    this->window_count_++;
  }
}

void Vevor7in1::compute_rate_window_(uint32_t &decoded, uint32_t &emitted) const {
  decoded = 0;
  emitted = 0;
  if (this->window_count_ < 2) {
    return;   // not enough to measure yet: at least two frames are needed, i.e. one interval
  }
  const size_t first = (this->window_head_ + RATE_WINDOW - this->window_count_) % RATE_WINDOW;
  for (size_t i = 0; i + 1 < this->window_count_; i++) {
    const size_t a = (first + i) % RATE_WINDOW;
    const size_t b = (first + i + 1) % RATE_WINDOW;
    const uint32_t gap = (uint32_t) ((this->window_counters_[b] - this->window_counters_[a]) & 0xFF);
    if (gap == 0u) {
      continue;   // the same counter twice: a re-log of the same line, not an emission
    }
    const uint32_t dt_ms = this->window_times_[b] - this->window_times_[a];
    const uint32_t time_units = (uint32_t) ((dt_ms + 256u) / 513u);   // 1 unit = 0.513 s
    uint32_t wraps = 0;
    if (time_units > gap) {
      wraps = (time_units - gap + 128u) / 256u;
    }
    const uint32_t delta = gap + 256u * wraps;
    uint32_t n = (delta + 19u) / 39u;   // 39 units = one emission from the station
    if (n == 0u) {
      n = 1u;
    }
    decoded++;          // the arriving frame of this pair was indeed received
    emitted += n;
  }
}

float Vevor7in1::get_reception_rate() const {
  uint32_t decoded = 0;
  uint32_t emitted = 0;
  this->compute_rate_window_(decoded, emitted);
  if (emitted == 0u) {
    return NAN;
  }
  return 100.0f * (float) decoded / (float) emitted;
}

uint32_t Vevor7in1::get_window_decoded() const {
  uint32_t decoded = 0;
  uint32_t emitted = 0;
  this->compute_rate_window_(decoded, emitted);
  return decoded;
}

uint32_t Vevor7in1::get_window_emitted() const {
  uint32_t decoded = 0;
  uint32_t emitted = 0;
  this->compute_rate_window_(decoded, emitted);
  return emitted;
}

}  // namespace vevor_7in1
}  // namespace esphome
