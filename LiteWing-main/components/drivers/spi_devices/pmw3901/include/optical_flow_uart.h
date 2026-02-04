/**
 * Holybro/ThoneFlow PMW3901 Optical Flow (UART streaming) backend
 *
 * Packet format (9 bytes, 19200 8N1):
 *  [0] 0xFE header
 *  [1] payload length (0x04)
 *  [2-5] dx/dy bytes
 *        Note: byte order differs across modules; firmware auto-detects.
 *  [6] checksum
 *  [7] surface quality
 *  [8] 0xAA footer
 *
 * The module exposes motion in the same `motionBurst_t` format used by the SPI
 * PMW3901 driver, so the flight loop can consume it interchangeably.
 */

#ifndef OPTICAL_FLOW_UART_H_
#define OPTICAL_FLOW_UART_H_

#include <stdbool.h>
#include <stdint.h>

#include "pmw3901.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  int16_t dx;
  int16_t dy;
  uint8_t quality;
} optical_flow_uart_sample_t;

typedef struct {
  uint8_t frame[9];
  uint8_t idx;
} optical_flow_uart_decoder_t;

/**
 * Initialize a decoder state machine instance.
 */
void opticalFlowUartDecoderInit(optical_flow_uart_decoder_t *dec);

/**
 * Consume one byte from the UART stream.
 *
 * Returns true and fills `out` when a full valid frame has been decoded.
 */
bool opticalFlowUartDecoderConsumeByte(optical_flow_uart_decoder_t *dec, uint8_t b, optical_flow_uart_sample_t *out);

/**
 * Parse and validate a single 9-byte UART frame.
 *
 * Returns true on success and fills `out`.
 */
bool opticalFlowUartParseFrame(const uint8_t frame[9], optical_flow_uart_sample_t *out);

/**
 * Initialize UART optical flow backend and start RX task.
 *
 * Returns true if initialization succeeded.
 */
bool opticalFlowUartInit(void);

/**
 * Read accumulated motion since last call (thread-safe).
 *
 * Populates `motion->deltaX`, `motion->deltaY`, `motion->squal` and sets
 * `motion->motion` to 0xB0 when new data was available since last read.
 */
void opticalFlowUartReadMotion(motionBurst_t *motion);

/**
 * Returns true if backend initialized.
 */
bool opticalFlowUartTest(void);

#ifdef __cplusplus
}
#endif

#endif /* OPTICAL_FLOW_UART_H_ */

