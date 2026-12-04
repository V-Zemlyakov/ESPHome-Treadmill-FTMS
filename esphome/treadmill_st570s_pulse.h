#pragma once
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esphome/core/log.h"
#include <vector>
#include <algorithm>
#include <string>
#include <cstdlib>
#include <cmath>

// Pulse-bus driver for UNIX Fit ST-570S (PSA-EX134D / 2023.06.16.PBJ.V1.8)
// Uses hardware RMT TX on GPIO17 and RMT RX heartbeat monitor on GPIO18.
namespace st570s_pulse {

static rmt_channel_handle_t s_tx_ch = nullptr;
static rmt_encoder_handle_t s_copy_enc = nullptr;
static rmt_channel_handle_t s_rx_red = nullptr;
static rmt_symbol_word_t s_rx_red_buf[48];
static rmt_receive_config_t s_rx_red_cfg;

static volatile uint32_t s_red_cnt = 0;
static volatile uint16_t s_red_last_h = 0;
static volatile int64_t s_red_last_us = 0;

static volatile bool s_run = false;
static volatile uint8_t s_speed = 132;     // 0x84 = 0.8 km/h
static volatile int s_period_ms = 520;
static volatile int s_active_kph_tenths = 0;
static bool s_inited = false;

static bool IRAM_ATTR rmt_red_cb(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *ed, void *ud) {
  if (ed->num_symbols > 0) {
    s_red_cnt++;
    s_red_last_h = ed->received_symbols[0].duration0;
    s_red_last_us = esp_timer_get_time();
  }
  rmt_receive(ch, s_rx_red_buf, sizeof(s_rx_red_buf), &s_rx_red_cfg);
  return false;
}

inline void queue_idle(int count = 1) {
  if (!s_tx_ch || !s_copy_enc) return;
  static rmt_symbol_word_t sym[1];
  sym[0].level0 = 1;
  sym[0].duration0 = 2432;
  sym[0].level1 = 0;
  sym[0].duration1 = 7520;
  rmt_transmit_config_t tcfg = {};
  tcfg.loop_count = 0;
  tcfg.flags.eot_level = 0;
  for (int i = 0; i < count; i++) {
    rmt_transmit(s_tx_ch, s_copy_enc, sym, sizeof(sym), &tcfg);
  }
}

inline void send_frame_exact(uint16_t word, std::vector<rmt_symbol_word_t> &storage, bool tail_one = false) {
  if (!s_tx_ch || !s_copy_enc) return;
  struct Seg { uint32_t lv; uint32_t us; };
  std::vector<Seg> segs;
  segs.reserve(42);
  auto add_seg = [&](uint32_t lv, uint32_t us) {
    if (!segs.empty() && segs.back().lv == lv) segs.back().us += us;
    else segs.push_back({lv, us});
  };

  for (int i = 15; i >= 0; i--) {
    bool bit = (word >> i) & 1;
    if (!bit) {
      add_seg(1, 2432);
      add_seg(0, 815);
    } else {
      add_seg(0, 1630);
      add_seg(1, 815);
      add_seg(0, 815);
    }
  }
  if (tail_one) {
    add_seg(0, 1630);
    add_seg(1, 815);
  } else {
    add_seg(1, 2432);
  }
  add_seg(0, 7520);

  storage.clear();
  for (size_t i = 0; i < segs.size(); i += 2) {
    rmt_symbol_word_t s;
    s.level0 = segs[i].lv;
    s.duration0 = segs[i].us;
    s.level1 = (i + 1 < segs.size()) ? segs[i + 1].lv : 0;
    s.duration1 = (i + 1 < segs.size()) ? segs[i + 1].us : 0;
    storage.push_back(s);
  }

  rmt_transmit_config_t tcfg = {};
  tcfg.loop_count = 0;
  tcfg.flags.eot_level = 0;
  rmt_transmit(s_tx_ch, s_copy_enc, storage.data(), storage.size() * sizeof(rmt_symbol_word_t), &tcfg);
}

static void tx_task(void *arg) {
  std::vector<rmt_symbol_word_t> bufs[4];
  int burst_toggle = 0;
  bool was_run = false;
  bool stopping = false;
  uint8_t cur_sp = 132;

  while (true) {
    bool run = s_run;
    uint8_t sp = s_speed;
    int period_ms = s_period_ms;

    if (run) {
      stopping = false;
      cur_sp = sp;
      was_run = true;
    } else if (was_run) {
      was_run = false;
      stopping = true;
    }

    if (run || stopping) {
      if (burst_toggle == 0) {
        send_frame_exact(0x55B4, bufs[0], true);
        send_frame_exact(0x55B3, bufs[1], false);
        send_frame_exact(0x5400 | cur_sp, bufs[2], cur_sp == 0x82);
        send_frame_exact(0x5500, bufs[3], false);
        if (stopping) {
          if (cur_sp > 0x84) cur_sp--;
          else if (cur_sp == 0x84) cur_sp = 0x82;
          else if (cur_sp == 0x82) cur_sp = 0x81;
          else stopping = false;
        }
      } else {
        send_frame_exact(0x55B4, bufs[0], true);
        send_frame_exact(0x55B3, bufs[1], false);
        send_frame_exact(0x5800, bufs[2], false);
        send_frame_exact(0x589E, bufs[3], false);
      }
      burst_toggle ^= 1;
      int idle_ticks = std::max(1, (period_ms - 248 + 5) / 10);
      int first_batch = std::min(idle_ticks, 10);
      queue_idle(first_batch);
      rmt_tx_wait_all_done(s_tx_ch, 1000);
      int rem = idle_ticks - first_batch;
      while (rem > 0) {
        int chunk = std::min(rem, 12);
        queue_idle(chunk);
        rmt_tx_wait_all_done(s_tx_ch, 500);
        rem -= chunk;
      }
    } else {
      burst_toggle = 0;
      send_frame_exact(0x544B, bufs[0], false);
      int idle_ticks = std::max(1, (period_ms - 62 + 5) / 10);
      int first_batch = std::min(idle_ticks, 12);
      queue_idle(first_batch);
      rmt_tx_wait_all_done(s_tx_ch, 1000);
      int rem = idle_ticks - first_batch;
      while (rem > 0) {
        int chunk = std::min(rem, 12);
        queue_idle(chunk);
        rmt_tx_wait_all_done(s_tx_ch, 500);
        rem -= chunk;
      }
    }
  }
}

inline void init() {
  if (s_inited) return;
  s_inited = true;

  rmt_tx_channel_config_t tx_cfg = {};
  tx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  tx_cfg.gpio_num = GPIO_NUM_17;
  tx_cfg.mem_block_symbols = 48;
  tx_cfg.resolution_hz = 1000000;
  tx_cfg.trans_queue_depth = 16;
  esp_err_t e1 = rmt_new_tx_channel(&tx_cfg, &s_tx_ch);
  rmt_copy_encoder_config_t enc_cfg = {};
  esp_err_t e2 = rmt_new_copy_encoder(&enc_cfg, &s_copy_enc);
  esp_err_t e3 = rmt_enable(s_tx_ch);
  if (e1 != ESP_OK || e2 != ESP_OK || e3 != ESP_OK) {
    ESP_LOGE("ST570S", "TX init err: %d %d %d", e1, e2, e3);
  }

  gpio_set_direction(GPIO_NUM_18, GPIO_MODE_INPUT);
  gpio_set_pull_mode(GPIO_NUM_18, GPIO_PULLUP_ONLY);
  rmt_rx_channel_config_t rx_cfg = {};
  rx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  rx_cfg.resolution_hz = 1000000;
  rx_cfg.mem_block_symbols = 48;
  rx_cfg.gpio_num = GPIO_NUM_18;
  if (rmt_new_rx_channel(&rx_cfg, &s_rx_red) == ESP_OK) {
    rmt_rx_event_callbacks_t cbs = {};
    cbs.on_recv_done = rmt_red_cb;
    rmt_rx_register_event_callbacks(s_rx_red, &cbs, nullptr);
    rmt_enable(s_rx_red);
    s_rx_red_cfg.signal_range_min_ns = 2000;
    s_rx_red_cfg.signal_range_max_ns = 5000000;
    rmt_receive(s_rx_red, s_rx_red_buf, sizeof(s_rx_red_buf), &s_rx_red_cfg);
  }

  xTaskCreate(tx_task, "st570s_tx", 4096, nullptr, 5, nullptr);
  ESP_LOGI("ST570S", "RMT pulse driver ready (GPIO17 TX, GPIO18 RX)");
}

// Convert tenths of km/h (e.g. 8 -> 0.8 km/h, 100 -> 10.0 km/h) to ST-570S 0x54VV code.
inline void set_speed_tenths(int tenths) {
  if (tenths <= 0) {
    s_run = false;
    s_active_kph_tenths = 0;
    return;
  }
  if (tenths < 8) tenths = 8;
  if (tenths > 140) tenths = 140;
  int code = 132 + (int) lroundf((tenths - 8) / 2.0f);
  if (code < 132) code = 132;
  if (code > 198) code = 198;
  s_speed = (uint8_t) code;
  s_run = true;
  s_active_kph_tenths = 8 + (code - 132) * 2;
}

// Intercepts [SETSPD:XXX] / [SETINC:XXX] from uart_send. Returns true if handled.
inline bool handle_cmd(const std::string &cmd) {
  if (cmd.rfind("[SETSPD:", 0) == 0) {
    int val = atoi(cmd.c_str() + 8);
    set_speed_tenths(val);
    return true;
  }
  if (cmd.rfind("[SETINC:", 0) == 0) {
    return true; // ST-570S has no incline motor
  }
  return false;
}

inline bool heartbeat_ok() {
  int64_t age_us = esp_timer_get_time() - s_red_last_us;
  return s_red_last_us > 0 && age_us < 500000;
}

}  // namespace st570s_pulse
