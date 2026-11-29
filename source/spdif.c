#include <arm_acle.h>
#include <string.h>
#include "spdif.h"

#define TAG "SPDIF"

#define SPDIF_PREAMBLE_M 0xE2
#define SPDIF_PREAMBLE_W 0xE4
#define SPDIF_PREAMBLE_B 0xE8

static uint64_t spdif_encode_biphase_mark(spdif_preamble_t preamble, uint32_t data)
{
  static uint8_t bmc_lut_0[16] = {
    0xCC, 0xCD, 0xCB, 0xCA,
    0xD3, 0xD2, 0xD4, 0xD5,
    0xB3, 0xB2, 0xB4, 0xB5,
    0xAC, 0xAD, 0xAB, 0xAA,
  };

  union
  {
    uint8_t byte[8];
    uint64_t raw;
  } bmc;

  switch (preamble)
  {
    case spdif_preamble_b:
      bmc.byte[7] = SPDIF_PREAMBLE_B;
      break;
    case spdif_preamble_m:
      bmc.byte[7] = SPDIF_PREAMBLE_M;
      break;
    case spdif_preamble_w:
      bmc.byte[7] = SPDIF_PREAMBLE_W;
      break;
  }

  bmc.byte[6] = bmc_lut_0[(data >> 24) & 0xF];
  bmc.byte[5] = bmc_lut_0[(data >> 20) & 0xF] ^ -(int)(bmc.byte[6] & 1);
  bmc.byte[4] = bmc_lut_0[(data >> 16) & 0xF] ^ -(int)(bmc.byte[5] & 1);
  bmc.byte[3] = bmc_lut_0[(data >> 12) & 0xF] ^ -(int)(bmc.byte[4] & 1);
  bmc.byte[2] = bmc_lut_0[(data >> 8) & 0xF] ^ -(int)(bmc.byte[3] & 1);
  bmc.byte[1] = bmc_lut_0[(data >> 4) & 0xF] ^ -(int)(bmc.byte[2] & 1);
  bmc.byte[0] = bmc_lut_0[(data >> 0) & 0xF] ^ -(int)(bmc.byte[1] & 1);

  return bmc.raw;
}

uint64_t spdif_build_subframe_ex(spdif_subframe_t* subframe, spdif_preamble_t preamble, spdif_sample_depth_t depth, int32_t sample, bool invalid)
{
  switch (depth)
  {
    case spdif_sample_depth_16:
      subframe->sample = (uint32_t)sample << 4;
      subframe->aux = 0;
      break;
    case spdif_sample_depth_20:
      subframe->sample = (uint32_t)sample;
      subframe->aux = 0;
      break;
    case spdif_sample_depth_24:
      subframe->sample = (uint32_t)(sample >> 4);
      subframe->aux = (uint32_t)(sample & 0xF);
      break;
  }

  subframe->validity = invalid ? 1 : 0;
  subframe->parity = 0;
  subframe->parity = __builtin_popcount(subframe->raw) % 2;

  return spdif_encode_biphase_mark(preamble, __rbit(subframe->raw));
}

uint64_t spdif_build_subframe(spdif_subframe_t* subframe, spdif_preamble_t preamble, spdif_sample_depth_t depth, int32_t sample)
{
  return spdif_build_subframe_ex(subframe, preamble, depth, sample, false);
}

static uint8_t spdif_sample_rate_code(double sample_rate_hz)
{
  long rate = (long)(sample_rate_hz + 0.5);
  switch (rate)
  {
    case 44100:  return 0x0; // 44.1 kHz
    case 48000:  return 0x2; // 48 kHz
    case 32000:  return 0x3; // 32 kHz
    case 22050:  return 0x4; // 22.05 kHz
    case 24000:  return 0x6; // 24 kHz
    case 88200:  return 0x8; // 88.2 kHz
    case 96000:  return 0xA; // 96 kHz
    case 176400: return 0xC; // 176.4 kHz
    case 192000: return 0xE; // 192 kHz
    default:     return 0x1; // Not indicated
  }
}

void spdif_populate_channel_status(spdif_block_t* block, double sample_rate_hz, spdif_sample_depth_t depth)
{
  spdif_pcm_channel_status_t channel_status_a;
  memset(&channel_status_a, 0, sizeof(spdif_pcm_channel_status_t));
  channel_status_a.aes3 = 0;
  channel_status_a.compressed = 0;
  channel_status_a.copy_permit = 1;
  channel_status_a.pcm_mode = 0;
  channel_status_a.mode = 0;
  channel_status_a.category_code = 0;
  channel_status_a.source_number = 0;
  channel_status_a.channel_number = 1;
  channel_status_a.sample_frequency = spdif_sample_rate_code(sample_rate_hz);
  channel_status_a.clock_accuracy = 0;

  switch (depth)
  {
    case spdif_sample_depth_16:
      channel_status_a.word_length = 0;
      channel_status_a.sample_word_length = 1;
      break;
    case spdif_sample_depth_20:
      channel_status_a.word_length = 0;
      channel_status_a.sample_word_length = 5;
      break;
    case spdif_sample_depth_24:
      channel_status_a.word_length = 1;
      channel_status_a.sample_word_length = 5;
      break;
  }
  channel_status_a.original_sampling_frequency = 0;

  spdif_pcm_channel_status_t channel_status_b = channel_status_a;
  channel_status_b.channel_number = 2;

  for (uint8_t i = 0; i < SPDIF_FRAME_COUNT; i++)
  {
    spdif_frame_t* frame = &block->frames[i];
    frame->a.channel_status = (channel_status_a.raw[i / 8] >> (i % 8)) & 1;
    frame->b.channel_status = (channel_status_b.raw[i / 8] >> (i % 8)) & 1;
  }
}
