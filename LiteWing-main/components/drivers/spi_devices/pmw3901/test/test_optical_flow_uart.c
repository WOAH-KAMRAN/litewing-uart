#include "unity.h"

#include "optical_flow_uart.h"

static uint8_t checksum_len_dxdy(const uint8_t frame[9])
{
  uint16_t sum = 0;
  sum += frame[1];
  sum += frame[2];
  sum += frame[3];
  sum += frame[4];
  sum += frame[5];
  return (uint8_t)(sum & 0xFFu);
}

static void make_frame(uint8_t frame[9], int16_t dx, int16_t dy, uint8_t qual)
{
  frame[0] = 0xFE;
  frame[1] = 0x04;
  // low byte first (CX-OF compatible)
  frame[2] = (uint8_t)(dx & 0xFF);
  frame[3] = (uint8_t)((dx >> 8) & 0xFF);
  frame[4] = (uint8_t)(dy & 0xFF);
  frame[5] = (uint8_t)((dy >> 8) & 0xFF);
  frame[6] = checksum_len_dxdy(frame);
  frame[7] = qual;
  frame[8] = 0xAA;
}

TEST_CASE("opticalFlowUartParseFrame parses valid frame", "[optflow][uart]")
{
  uint8_t frame[9];
  make_frame(frame, (int16_t)-10, (int16_t)20, (uint8_t)77);

  optical_flow_uart_sample_t out = {0};
  TEST_ASSERT_TRUE(opticalFlowUartParseFrame(frame, &out));
  TEST_ASSERT_EQUAL_INT16(-10, out.dx);
  TEST_ASSERT_EQUAL_INT16(20, out.dy);
  TEST_ASSERT_EQUAL_UINT8(77, out.quality);
}

TEST_CASE("opticalFlowUartParseFrame rejects bad footer", "[optflow][uart]")
{
  uint8_t frame[9];
  make_frame(frame, (int16_t)1, (int16_t)2, (uint8_t)3);
  frame[8] = 0x00;

  optical_flow_uart_sample_t out = {0};
  TEST_ASSERT_FALSE(opticalFlowUartParseFrame(frame, &out));
}

TEST_CASE("opticalFlowUartParseFrame rejects bad checksum", "[optflow][uart]")
{
  uint8_t frame[9];
  make_frame(frame, (int16_t)1, (int16_t)2, (uint8_t)3);
  frame[6] ^= 0xFF;

  optical_flow_uart_sample_t out = {0};
  TEST_ASSERT_FALSE(opticalFlowUartParseFrame(frame, &out));
}

TEST_CASE("opticalFlowUartDecoderConsumeByte re-syncs and decodes two frames", "[optflow][uart]")
{
  optical_flow_uart_decoder_t dec;
  opticalFlowUartDecoderInit(&dec);

  uint8_t frame1[9];
  uint8_t frame2[9];
  make_frame(frame1, (int16_t)100, (int16_t)-200, (uint8_t)10);
  make_frame(frame2, (int16_t)-1, (int16_t)-2, (uint8_t)99);

  // junk then partial frame then full frames back-to-back
  const uint8_t junk[] = {0x00, 0x01, 0xFE, 0x00, 0x02, 0x03};

  optical_flow_uart_sample_t out;
  bool got1 = false;
  bool got2 = false;

  for (size_t i = 0; i < sizeof(junk); i++) {
    (void)opticalFlowUartDecoderConsumeByte(&dec, junk[i], &out);
  }

  for (size_t i = 0; i < sizeof(frame1); i++) {
    if (opticalFlowUartDecoderConsumeByte(&dec, frame1[i], &out)) {
      got1 = true;
      TEST_ASSERT_EQUAL_INT16(100, out.dx);
      TEST_ASSERT_EQUAL_INT16(-200, out.dy);
      TEST_ASSERT_EQUAL_UINT8(10, out.quality);
    }
  }

  for (size_t i = 0; i < sizeof(frame2); i++) {
    if (opticalFlowUartDecoderConsumeByte(&dec, frame2[i], &out)) {
      got2 = true;
      TEST_ASSERT_EQUAL_INT16(-1, out.dx);
      TEST_ASSERT_EQUAL_INT16(-2, out.dy);
      TEST_ASSERT_EQUAL_UINT8(99, out.quality);
    }
  }

  TEST_ASSERT_TRUE(got1);
  TEST_ASSERT_TRUE(got2);
}

