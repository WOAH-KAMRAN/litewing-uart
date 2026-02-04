/*
 * UART optical flow backend for Holybro/ThoneFlow PMW3901 modules.
 *
 * This driver receives a continuous byte stream on a UART and extracts 9-byte
 * frames, validates them, and accumulates dx/dy until consumed by the flight loop.
 */

#include "optical_flow_uart.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_timer.h"
#include "driver/uart.h"

#include "config.h"
#include "system.h"

#define OF_UART_HEADER (0xFEu)
#define OF_UART_FOOTER (0xAAu)
#define OF_UART_PAYLOAD_LEN (0x04u)
#define OF_UART_FRAME_LEN (9u)

#ifndef CONFIG_OPTICAL_FLOW_UART_PORT
// Kconfig default should define these when UART backend selected, but keep sane fallbacks.
#define CONFIG_OPTICAL_FLOW_UART_PORT 1
#endif
#ifndef CONFIG_OPTICAL_FLOW_UART_BAUD
#define CONFIG_OPTICAL_FLOW_UART_BAUD 19200
#endif
#ifndef CONFIG_OPTICAL_FLOW_UART_RX_PIN
#define CONFIG_OPTICAL_FLOW_UART_RX_PIN 13
#endif
#ifndef CONFIG_OPTICAL_FLOW_UART_TX_PIN
#define CONFIG_OPTICAL_FLOW_UART_TX_PIN -1
#endif
#ifndef CONFIG_OPTICAL_FLOW_UART_RX_BUF_SIZE
#define CONFIG_OPTICAL_FLOW_UART_RX_BUF_SIZE 512
#endif

static bool s_isInit = false;
static SemaphoreHandle_t s_lock = NULL;

static int32_t s_accDx = 0;
static int32_t s_accDy = 0;
static uint8_t s_lastQual = 0;
static bool s_hasNewData = false;
static int64_t s_lastValidFrameUs = 0;

static optical_flow_uart_decoder_t s_dec;

static uart_port_t getUartPort(void)
{
  // UART port numbering in ESP-IDF: UART_NUM_0/1/2
  int port = CONFIG_OPTICAL_FLOW_UART_PORT;
  if (port < 0) {
    port = 1;
  }
  if (port > UART_NUM_2) {
    port = UART_NUM_1;
  }
  return (uart_port_t)port;
}

static uint8_t calcChecksum(const uint8_t frame[OF_UART_FRAME_LEN])
{
  // Common implementation for these modules: 8-bit sum of length + dx/dy bytes.
  uint16_t sum = 0;
  sum += frame[1];
  sum += frame[2];
  sum += frame[3];
  sum += frame[4];
  sum += frame[5];
  return (uint8_t)(sum & 0xFFu);
}

static bool checksumMatchesAnyKnown(const uint8_t frame[OF_UART_FRAME_LEN])
{
  const uint8_t cks = frame[6];

  // Candidate 1: sum(len + dx/dy bytes)
  if (cks == calcChecksum(frame)) {
    return true;
  }

  // Candidate 2: sum(dx/dy bytes only)
  uint16_t sum = 0;
  sum += frame[2];
  sum += frame[3];
  sum += frame[4];
  sum += frame[5];
  if (cks == (uint8_t)(sum & 0xFFu)) {
    return true;
  }

  // Candidate 3: sum(len + dx/dy + quality)
  sum = 0;
  sum += frame[1];
  sum += frame[2];
  sum += frame[3];
  sum += frame[4];
  sum += frame[5];
  sum += frame[7];
  if (cks == (uint8_t)(sum & 0xFFu)) {
    return true;
  }

  // Candidate 4: XOR(len + dx/dy bytes)
  uint8_t x = 0;
  x ^= frame[1];
  x ^= frame[2];
  x ^= frame[3];
  x ^= frame[4];
  x ^= frame[5];
  if (cks == x) {
    return true;
  }

  return false;
}

void opticalFlowUartDecoderInit(optical_flow_uart_decoder_t *dec)
{
  if (dec == NULL) {
    return;
  }
  dec->idx = 0;
  memset(dec->frame, 0, sizeof(dec->frame));
}

bool opticalFlowUartDecoderConsumeByte(optical_flow_uart_decoder_t *dec, uint8_t b, optical_flow_uart_sample_t *out)
{
  if (dec == NULL || out == NULL) {
    return false;
  }

  // wait for header
  if (dec->idx == 0) {
    if (b == OF_UART_HEADER) {
      dec->frame[dec->idx++] = b;
    }
    return false;
  }

  dec->frame[dec->idx++] = b;

  if (dec->idx < OF_UART_FRAME_LEN) {
    return false;
  }

  // Full frame collected; reset decoder regardless of validity.
  dec->idx = 0;

  return opticalFlowUartParseFrame(dec->frame, out);
}

bool opticalFlowUartParseFrame(const uint8_t frame[OF_UART_FRAME_LEN], optical_flow_uart_sample_t *out)
{
  if (frame == NULL || out == NULL) {
    return false;
  }

  if (frame[0] != OF_UART_HEADER) {
    return false;
  }
  if (frame[1] != OF_UART_PAYLOAD_LEN) {
    return false;
  }
  if (frame[8] != OF_UART_FOOTER) {
    return false;
  }

  if (!checksumMatchesAnyKnown(frame)) {
    return false;
  }

  // Different PMW3901 UART modules use different byte orders in the stream.
  // Some are CX-OF compatible (low byte first), others document high byte first.
  // Decode both and pick the most plausible (smallest magnitude) to avoid
  // huge erroneous deltas that will be discarded as outliers upstream.
  const int16_t dx_be = (int16_t)(((uint16_t)frame[2] << 8) | frame[3]);
  const int16_t dx_le = (int16_t)(((uint16_t)frame[3] << 8) | frame[2]);
  const int16_t dy_be = (int16_t)(((uint16_t)frame[4] << 8) | frame[5]);
  const int16_t dy_le = (int16_t)(((uint16_t)frame[5] << 8) | frame[4]);

  out->dx = (abs(dx_le) < abs(dx_be)) ? dx_le : dx_be;
  out->dy = (abs(dy_le) < abs(dy_be)) ? dy_le : dy_be;
  out->quality = frame[7];
  return true;
}

static void opticalFlowUartRxTask(void *param)
{
  (void)param;

  const uart_port_t uart_num = getUartPort();
  uint8_t buf[64];

  while (1) {
    const int n = uart_read_bytes(uart_num, buf, sizeof(buf), pdMS_TO_TICKS(100));
    if (n > 0) {
      for (int i = 0; i < n; i++) {
        optical_flow_uart_sample_t sample;
        if (opticalFlowUartDecoderConsumeByte(&s_dec, buf[i], &sample)) {
          if (s_lock != NULL) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_accDx += sample.dx;
            s_accDy += sample.dy;
            s_lastQual = sample.quality;
            s_hasNewData = true;
            s_lastValidFrameUs = esp_timer_get_time();
            xSemaphoreGive(s_lock);
          }
        }
      }
    }
    // Avoid starving lower-priority tasks if bytes are continuous.
    taskYIELD();
  }
}

bool opticalFlowUartInit(void)
{
  if (s_isInit) {
    return true;
  }

  const uart_port_t uart_num = getUartPort();

  const uart_config_t uart_config = {
      .baud_rate = CONFIG_OPTICAL_FLOW_UART_BAUD,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .source_clk = UART_SCLK_DEFAULT,
  };

  if (uart_param_config(uart_num, &uart_config) != ESP_OK) {
    return false;
  }

  const int txPinCfg = CONFIG_OPTICAL_FLOW_UART_TX_PIN;
  const int rxPinCfg = CONFIG_OPTICAL_FLOW_UART_RX_PIN;

  int tx_pin = UART_PIN_NO_CHANGE;
  if (txPinCfg >= 0) {
    tx_pin = txPinCfg;
  }

  if (uart_set_pin(uart_num, tx_pin, rxPinCfg, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
    return false;
  }

  // Install driver with RX buffer; no TX buffer needed for stream-only operation.
  if (uart_driver_install(uart_num, CONFIG_OPTICAL_FLOW_UART_RX_BUF_SIZE, 0, 0, NULL, 0) != ESP_OK) {
    return false;
  }

  s_lock = xSemaphoreCreateMutex();
  if (s_lock == NULL) {
    return false;
  }

  opticalFlowUartDecoderInit(&s_dec);
  s_lastValidFrameUs = 0;

  // Start RX task
  BaseType_t ok = xTaskCreate(opticalFlowUartRxTask,
                             "OF-UART",
                             2 * configBASE_STACK_SIZE,
                             NULL,
                             FLOW_TASK_PRI,
                             NULL);
  if (ok != pdPASS) {
    return false;
  }

  s_isInit = true;
  return true;
}

void opticalFlowUartReadMotion(motionBurst_t *motion)
{
  if (motion == NULL) {
    return;
  }

  memset(motion, 0, sizeof(*motion));

  if (!s_isInit || s_lock == NULL) {
    return;
  }

  xSemaphoreTake(s_lock, portMAX_DELAY);

  const int32_t dx = s_accDx;
  const int32_t dy = s_accDy;
  const uint8_t qual = s_lastQual;
  const bool hasNew = s_hasNewData;

  s_accDx = 0;
  s_accDy = 0;
  s_hasNewData = false;

  xSemaphoreGive(s_lock);

  // Clamp to int16 range to match SPI driver's output type
  if (dx > INT16_MAX) {
    motion->deltaX = INT16_MAX;
  } else if (dx < INT16_MIN) {
    motion->deltaX = INT16_MIN;
  } else {
    motion->deltaX = (int16_t)dx;
  }

  if (dy > INT16_MAX) {
    motion->deltaY = INT16_MAX;
  } else if (dy < INT16_MIN) {
    motion->deltaY = INT16_MIN;
  } else {
    motion->deltaY = (int16_t)dy;
  }

  motion->squal = qual;

  // Flowdeck expects motion==0xB0 to enqueue a measurement
  motion->motion = hasNew ? 0xB0 : 0x00;

  // shutter is not available from UART stream; leave 0
}

bool opticalFlowUartTest(void)
{
  if (!s_isInit || s_lock == NULL) {
    return false;
  }

  // Require that at least one valid frame has been received recently.
  const int64_t now = esp_timer_get_time();

  xSemaphoreTake(s_lock, portMAX_DELAY);
  const int64_t last = s_lastValidFrameUs;
  xSemaphoreGive(s_lock);

  if (last == 0) {
    return false;
  }

  // 0.5s timeout is generous for 66-95Hz sensors
  return (now - last) < 500000;
}

