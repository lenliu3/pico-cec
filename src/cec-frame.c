#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"

#include "cec-frame.h"
#include "cec-log.h"

TaskHandle_t xCECTask;

static cec_message_t rx_message = {.data = {0x0}, .len = 0};
static cec_frame_t rx_frame = {.message = &rx_message};

/* CEC statistics. */
static cec_frame_stats_t cec_stats;

/**
 * Pull the CEC line high at the specified time.
 */
static int64_t ack_high(alarm_id_t alarm, void *user_data) {
  gpio_set_dir(CEC_PIN, GPIO_IN);

  return 0;
}

static void frame_rx_isr(uint gpio, uint32_t events) {
  uint64_t low_time = 0;
  gpio_acknowledge_irq(gpio, events);
  gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
  // printf("state = %d, byte = %d, bit = %d\n", rx_frame.state, rx_frame.byte, rx_frame.bit);
  switch (rx_frame.state) {
    case CEC_FRAME_STATE_START_LOW:
      rx_frame.start = time_us_64();
      rx_frame.state = CEC_FRAME_STATE_START_HIGH;
      gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_RISE, true);
      return;
    case CEC_FRAME_STATE_START_HIGH:
      low_time = time_us_64() - rx_frame.start;
      if (low_time >= 3500 && low_time <= 3900) {
        rx_frame.first = true;
        rx_frame.byte = 0;
        rx_frame.bit = 0;
        rx_frame.state = CEC_FRAME_STATE_DATA_LOW;
        gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_FALL, true);
      } else {
        rx_frame.state = CEC_FRAME_STATE_ABORT;
        xTaskNotifyIndexedFromISR(xCECTask, NOTIFY_RX, NOTIFY_RX_ABORT, eSetBits, NULL);
      }
      return;
    case CEC_FRAME_STATE_EOM_LOW:
      rx_frame.byte++;
      rx_frame.bit = 0;
    case CEC_FRAME_STATE_DATA_LOW: {
      uint64_t min_time = rx_frame.first ? 4300 : 2050;
      uint64_t max_time = rx_frame.first ? 4700 : 2750;
      uint64_t bit_time = time_us_64() - rx_frame.start;
      if (bit_time >= min_time && bit_time <= max_time) {
        rx_frame.start = time_us_64();
        if (rx_frame.state == CEC_FRAME_STATE_EOM_LOW) {
          rx_frame.state = CEC_FRAME_STATE_EOM_HIGH;
        } else {
          rx_frame.state = CEC_FRAME_STATE_DATA_HIGH;
        }
        rx_frame.first = false;
        gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_RISE, true);
      } else {
        rx_frame.state = CEC_FRAME_STATE_ABORT;
        xTaskNotifyIndexedFromISR(xCECTask, NOTIFY_RX, NOTIFY_RX_ABORT, eSetBits, NULL);
      }
    }
      return;
    case CEC_FRAME_STATE_EOM_HIGH:
    case CEC_FRAME_STATE_DATA_HIGH:
      low_time = time_us_64() - rx_frame.start;
      uint8_t bit = false;
      if (low_time >= 400 && low_time <= 800) {
        bit = true;
      } else if (low_time >= 1300 && low_time <= 1700) {
        bit = false;
      } else {
        rx_frame.state = CEC_FRAME_STATE_ABORT;
        xTaskNotifyIndexedFromISR(xCECTask, NOTIFY_RX, NOTIFY_RX_ABORT, eSetBits, NULL);
        return;
      }
      if (rx_frame.state == CEC_FRAME_STATE_EOM_HIGH) {
        rx_frame.eom = bit;
        rx_frame.state = CEC_FRAME_STATE_ACK_LOW;
      } else {
        rx_frame.message->data[rx_frame.byte] <<= 1;
        rx_frame.message->data[rx_frame.byte] |= bit ? 0x01 : 0x00;
        rx_frame.bit++;
        if (rx_frame.bit > 7) {
          rx_frame.state = CEC_FRAME_STATE_EOM_LOW;
        } else {
          rx_frame.state = CEC_FRAME_STATE_DATA_LOW;
        }
      }
      gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_FALL, true);
      return;
    case CEC_FRAME_STATE_ACK_LOW:
      rx_frame.start = time_us_64();
      // send ack by changing ack from 1 to 0
      uint8_t tgt_addr = rx_frame.message->data[0] & 0x0f;
      if ((tgt_addr != 0x0f) && (tgt_addr == rx_frame.address)) {
        rx_frame.state = CEC_FRAME_STATE_ACK_END;
        gpio_set_dir(CEC_PIN, GPIO_OUT);  // pull low, then schedule pull high
        add_alarm_at(from_us_since_boot(rx_frame.start + 1500), ack_high, NULL, true);
        rx_frame.ack = true;
      }
      rx_frame.state = CEC_FRAME_STATE_ACK_HIGH;
      gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_RISE, true);
      return;
    case CEC_FRAME_STATE_ACK_HIGH:
      low_time = time_us_64() - rx_frame.start;
      if ((low_time >= 400 && low_time <= 800) || (low_time >= 1300 && low_time <= 1700)) {
        rx_frame.state = CEC_FRAME_STATE_ACK_END;
      } else {
        rx_frame.state = CEC_FRAME_STATE_ABORT;
        xTaskNotifyIndexedFromISR(xCECTask, NOTIFY_RX, NOTIFY_RX_ABORT, eSetBits, NULL);
        return;
      }
      // fall through
    case CEC_FRAME_STATE_ACK_END:
      if (rx_frame.eom) {
        rx_frame.state = CEC_FRAME_STATE_END;
      } else {
        rx_frame.state = CEC_FRAME_STATE_DATA_LOW;
        gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_FALL, true);
        return;
      }
      // finish receiving frame
    case CEC_FRAME_STATE_END:
    default:
      rx_frame.message->len = rx_frame.byte;
      xTaskNotifyIndexedFromISR(xCECTask, NOTIFY_RX, NOTIFY_RX_RX, eSetBits, NULL);
  }
}

void cec_frame_recv(cec_message_t *message, uint8_t address, uint32_t timeout) {
  // printf("cec_frame_recv\n");
  rx_frame.address = address;
  rx_frame.state = CEC_FRAME_STATE_START_LOW;
  rx_frame.ack = false;
  memset(&rx_frame.message->data[0], 0, CEC_FRAME_MAX_LEN);
  gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_FALL, true);

  uint32_t notify = 0;

  /* Wait for an RX notification: RX_RX (default), RX_ABORT or RX_TX */
  if (xTaskNotifyWaitIndexed(NOTIFY_RX, 0x00, 0xffffffff, &notify, timeout) == pdFALSE) {
    // No frame within the timeout: stop listening and report nothing.
    gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
    message->len = 0;
    return;
  }

  if (notify == NOTIFY_RX_TX) {
    gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
    return;
  } else if (notify == NOTIFY_RX_ABORT) {
    // printf("ABORT\n");
    cec_stats.rx_abort_frames++;
    message->len = 0;
    return;
  }

  memcpy(message, rx_frame.message, rx_frame.message->len);
  // printf("high water mark = %lu\n", uxTaskGetStackHighWaterMark(xCECTask));

  message->len = rx_frame.message->len;
  cec_log_frame(&rx_frame, true);

  cec_stats.rx_frames++;
  return;
}

static bool frame_tx(const cec_message_t *message) {
  unsigned char i = 0;

  // wait 7 bit times of idle before sending
  while (i < 7) {
    vTaskDelay(pdMS_TO_TICKS(2.4));
    if (gpio_get(CEC_PIN)) {
      i++;
    } else {
      // reset
      i = 0;
    }
  }

  bool ack = false;
  const unsigned int len = message->len;

  // Bit-bang the whole frame with the scheduler suspended, so no task switch
  // can stretch a bit time past the CEC window. Interrupts stay enabled (USB
  // keeps running); their brief preemption is well inside CEC's ~200us
  // per-bit tolerance. The alarm-driven state machine this replaces lost
  // frames to scheduling jitter on this RP2350 build.
  vTaskSuspendAll();

  // Start bit: 3.7ms low, then released high to 4.5ms total.
  gpio_set_dir(CEC_PIN, GPIO_OUT);
  busy_wait_us(3700);
  gpio_set_dir(CEC_PIN, GPIO_IN);
  busy_wait_us(800);

  for (unsigned int byte = 0; byte < len; byte++) {
    uint8_t data = message->data[byte];
    for (int bit = 7; bit >= 0; bit--) {
      uint32_t low = (data & (1u << bit)) ? 600 : 1500;
      gpio_set_dir(CEC_PIN, GPIO_OUT);
      busy_wait_us(low);
      gpio_set_dir(CEC_PIN, GPIO_IN);
      busy_wait_us(2400 - low);
    }

    // EOM bit: 0 (1.5ms low) when more blocks follow, 1 (0.6ms low) on the last.
    uint32_t eom_low = (byte < len - 1) ? 1500 : 600;
    gpio_set_dir(CEC_PIN, GPIO_OUT);
    busy_wait_us(eom_low);
    gpio_set_dir(CEC_PIN, GPIO_IN);
    busy_wait_us(2400 - eom_low);

    // ACK bit: drive 0.6ms low then release; the follower pulls low to ack.
    // Sample at ~1.05ms (inside the 0.85-1.25ms window) on the final block.
    gpio_set_dir(CEC_PIN, GPIO_OUT);
    busy_wait_us(600);
    gpio_set_dir(CEC_PIN, GPIO_IN);
    busy_wait_us(450);
    if (byte == len - 1 && gpio_get(CEC_PIN) == false) {
      ack = true;
    }
    busy_wait_us(1350);
  }

  xTaskResumeAll();

  cec_frame_t frame = {.message = (cec_message_t *)message, .ack = ack};
  cec_log_frame(&frame, false);

  if (ack) {
    cec_stats.tx_frames++;
  } else {
    cec_stats.tx_noack_frames++;
  }

  return ack;
}

bool cec_frame_send(const cec_message_t *message) {
  // disable GPIO ISR for sending
  gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
  return frame_tx(message);
}

void cec_frame_get_stats(cec_frame_stats_t *stats) {
  *stats = cec_stats;
}

void cec_frame_init(void) {
  gpio_init(CEC_PIN);
  gpio_pull_up(CEC_PIN);  // internal pull-up (no external resistor)
  gpio_set_dir(CEC_PIN, GPIO_IN);

  gpio_set_irq_callback(&frame_rx_isr);
  irq_set_enabled(IO_IRQ_BANK0, true);
  gpio_set_irq_enabled(CEC_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
}
