#include <alsa/asoundlib.h>
#include <argp.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "bcm283x.h"
#include "git_version.h"
#include "log.h"
#include "memory.h"
#include "raspdif.h"
#include "spdif.h"
#include "utils.h"

#define TAG "MAIN"

// Silent muted (validity=1) carrier lead-in (ms) when locking a new rate
#define ALOOP_PREROLL_MS 180
// Short linear micro-fade-in (ms) on first non-zero sample (bit-perfect thereafter)
#define ALOOP_FADE_IN_MS 15
// Default idle carrier rate in --alsa DVD-player mode when -r is not specified
#define ALOOP_DEFAULT_IDLE_RATE 48000U

static struct
{
  bool hw_initialized;
  bool stream_running;
  memory_physical_t memory;
  dma_channel_t dma_channel;
  uint8_t frame_index;
  uint32_t buffer_pos;
  struct
  {
    raspdif_control_t* bus;
    raspdif_control_t* virtual;
  } control;
} raspdif;

static volatile sig_atomic_t g_running = 1;
static double g_clock_ppm = 0.0;

typedef struct raspdif_arguments_t
{
  const char* file;
  const char* alsa_device;
  bool verbose;
  bool keep_alive;
  bool pcm_disable;
  bool rate_specified;
  int dma_channel; // -1 = model default
  double sample_rate;
  double clock_ppm;
  raspdif_format_t format;
} raspdif_arguments_t;

const char* argp_program_version = "raspdif " GIT_VERSION " (ALSA auto-rate)";
const char* argp_program_bug_address = "https://github.com/mill1000/raspdif/issues";

static struct argp_option options[] = {
  {"alsa", 'a', "DEVICE", 0, "Read directly from ALSA snd-aloop capture device (e.g. hw:Loopback,1,0) with automatic sample rate switching."},
  {"input", 'i', "INPUT_FILE", 0, "Read data from file instead of stdin."},
  {"rate", 'r', "RATE", 0, "Set sample rate (file/stdin mode, or initial idle carrier rate in --alsa mode)."},
  {"format", 'f', "FORMAT", 0, "Set audio sample format to s16le or s24le (file/stdin mode). Default: s16le"},
  {"no-keep-alive", 'k', 0, 0, "Don't send silent noise during underrun (file/stdin mode)."},
  {"disable-pcm-on-idle", 'd', 0, 0, "Disable S/PDIF carrier on idle/underrun instead of keeping digital-zero lock."},
  {"dma-channel", 'c', "CHANNEL", 0, "DMA channel to use. Default: 10 on Pi 4, 13 otherwise"},
  {"clock-ppm", 'p', "PPM", 0, "Pi quartz crystal calibration offset in ppm (positive if crystal runs fast). Default: 0"},
  {"verbose", 'v', 0, 0, "Enable debug messages."},
  {0},
};

static error_t parse_opt(int key, char* arg, struct argp_state* state)
{
  raspdif_arguments_t* arguments = state->input;
  switch (key)
  {
    case 'a':
      arguments->alsa_device = arg;
      break;
    case 'f':
      if (strcmp("s16le", arg) == 0)
        arguments->format = raspdif_format_s16le;
      else if (strcmp("s24le", arg) == 0)
        arguments->format = raspdif_format_s24le;
      else
      {
        LOGF(TAG, "Unrecognized format '%s'", arg);
        return EINVAL;
      }
      break;
    case 'i':
      arguments->file = arg;
      break;
    case 'r':
      arguments->sample_rate = strtod(arg, NULL);
      arguments->rate_specified = true;
      break;
    case 'v':
      arguments->verbose = true;
      break;
    case 'k':
      arguments->keep_alive = false;
      break;
    case 'd':
      arguments->pcm_disable = true;
      break;
    case 'p':
    {
      char* end = NULL;
      double ppm = strtod(arg, &end);
      if (end == arg || *end != '\0' || ppm < -500.0 || ppm > 500.0)
      {
        LOGF(TAG, "Invalid clock calibration '%s' (expected -500..500 ppm)", arg);
        return EINVAL;
      }
      arguments->clock_ppm = ppm;
      break;
    }
    case 'c':
    {
      char* end = NULL;
      long channel = strtol(arg, &end, 10);
      if (end == arg || *end != '\0' || channel < 0 || channel >= dma_channel_max)
      {
        LOGF(TAG, "Invalid DMA channel '%s'", arg);
        return EINVAL;
      }
      arguments->dma_channel = (int)channel;
      break;
    }
    default:
      return ARGP_ERR_UNKNOWN;
  }
  return 0;
}

static void raspdif_stream_stop(void)
{
  if (raspdif.stream_running)
    bcm283x_pcm_enable(false, false);
  bcm283x_dma_enable(raspdif.dma_channel, false);
  bcm283x_dma_reset(raspdif.dma_channel);
  bcm283x_pcm_reset();
  bcm283x_clock_enable(clock_peripheral_pcm, false);
  bcm283x_clock_wait_busy(clock_peripheral_pcm);
  raspdif.stream_running = false;
}

void raspdif_shutdown(void)
{
  if (!raspdif.hw_initialized)
    return;
  raspdif_stream_stop();
  memory_release_physical(&raspdif.memory);
  raspdif.hw_initialized = false;
}

static void raspdif_generate_dma_control_blocks(raspdif_control_t* b_control, raspdif_control_t* v_control)
{
  bcm283x_pcm_t* b_pcm = (bcm283x_pcm_t*)(BCM283X_BUS_PERIPHERAL_BASE + PCM_BASE_OFFSET);
  memset((void*)v_control->control_blocks, 0, RASPDIF_BUFFER_COUNT * sizeof(dma_control_block_t));

  for (size_t i = 0; i < RASPDIF_BUFFER_COUNT; i++)
  {
    dma_control_block_t* control = &v_control->control_blocks[i];
    control->transfer_information.NO_WIDE_BURSTS = 1;
    control->transfer_information.PERMAP = DMA_DREQ_PCM_TX;
    control->transfer_information.DEST_DREQ = 1;
    control->transfer_information.WAIT_RESP = 1;
    control->transfer_information.SRC_INC = 1;
    control->source_address = PTR32_CAST(&b_control->buffers[i]);
    control->destination_address = PTR32_CAST(&b_pcm->FIFO_A);
    control->transfer_length.XLENGTH = sizeof(raspdif_buffer_t);
    control->next_control_block = PTR32_CAST(&b_control->control_blocks[(i + 1) % RASPDIF_BUFFER_COUNT]);
  }

  assert(v_control->control_blocks[RASPDIF_BUFFER_COUNT - 1].next_control_block == PTR32_CAST(&b_control->control_blocks[0]));
}

static void raspdif_hw_init(dma_channel_t dma_channel)
{
  bcm283x_init();
  raspdif.dma_channel = dma_channel;
  LOGD(TAG, "Initializing hardware with DMA channel %d.", dma_channel);

  if (bcm283x_dma_active(dma_channel))
    LOGF(TAG, "DMA channel %d is active, probably in use by the kernel. Choose another with --dma-channel.", dma_channel);

  memory_physical_t memory = memory_allocate_physical(sizeof(raspdif_control_t));
  if (memory.address == PTR32_NULL)
    LOGF(TAG, "Failed to allocate physical memory.");

  raspdif.memory = memory;

  uint8_t* bus_base = (uint8_t*)(uintptr_t)memory.address;
  uint8_t* physical_base = bus_base - bcm283x_get_sdram_address();
  uint8_t* virtual_base = (uint8_t*)memory_map_physical((off_t)physical_base, sizeof(raspdif_control_t));
  if (virtual_base == NULL)
  {
    memory_release_physical(&memory);
    LOGF(TAG, "Failed to map physical memory.");
  }

  raspdif_control_t* b_control = (raspdif_control_t*)bus_base;
  raspdif_control_t* v_control = (raspdif_control_t*)virtual_base;
  raspdif_generate_dma_control_blocks(b_control, v_control);

  raspdif.control.bus = b_control;
  raspdif.control.virtual = v_control;
  raspdif.hw_initialized = true;

  gpio_configuration_t gpio_config;
  gpio_config.event_detect = gpio_event_detect_none;
  gpio_config.function = gpio_function_af0;
  gpio_config.pull = gpio_pull_no_change;
  bcm283x_gpio_configure_mask(1 << 21, &gpio_config);

  raspdif_stream_stop();
}

static bool raspdif_stream_configure(double sample_rate_hz)
{
  double spdif_clock = sample_rate_hz * 64.0 * 2.0;
  double pll_freq_hz = (bcm283x_is_model_pi4() ? 750e6 : 500e6) * (1.0 + g_clock_ppm * 1e-6);
  double divisor = pll_freq_hz / spdif_clock;
  double divi_d = 0.0;
  double divf_d = round(4096.0 * modf(divisor, &divi_d));
  if (divf_d >= 4096.0)
  {
    divi_d += 1.0;
    divf_d = 0.0;
  }
  if (divi_d < 1.0 || divi_d >= 4096.0)
  {
    LOGW(TAG, "Sample rate %g Hz out of PCM clock divisor range (DIVI=%g).", sample_rate_hz, divi_d);
    return false;
  }

  raspdif_stream_stop();

  raspdif.frame_index = 0;
  raspdif.buffer_pos = 0;

  bcm283x_dma_reset(raspdif.dma_channel);
  bcm283x_dma_set_control_block(raspdif.dma_channel, raspdif.control.bus->control_blocks);

  LOGD(TAG, "Calculated SPDIF clock %g Hz for %g Hz (DIVI=%u, DIVF=%u, cal=%+.1f ppm).",
       spdif_clock, sample_rate_hz, (unsigned int)divi_d, (unsigned int)divf_d, g_clock_ppm);

  clock_configuration_t clock_config;
  clock_config.source = clock_source_plld;
  clock_config.mash = clock_mash_filter_1_stage;
  clock_config.invert = false;
  clock_config.divi = (uint16_t)divi_d;
  clock_config.divf = (uint16_t)divf_d;
  bcm283x_clock_configure(clock_peripheral_pcm, &clock_config);
  bcm283x_clock_enable(clock_peripheral_pcm, true);

  bcm283x_pcm_reset();

  pcm_configuration_t pcm_config;
  memset(&pcm_config, 0, sizeof(pcm_configuration_t));
  pcm_config.frame_sync.length = 1;
  pcm_config.frame_sync.invert = false;
  pcm_config.frame_sync.mode = pcm_frame_sync_master;
  pcm_config.clock.invert = false;
  pcm_config.clock.mode = pcm_clock_master;
  pcm_config.frame.tx_mode = pcm_frame_unpacked;
  pcm_config.frame.rx_mode = pcm_frame_unpacked;
  pcm_config.frame.length = 32;
  bcm283x_pcm_configure(&pcm_config);

  pcm_dma_config_t dma_config;
  memset(&dma_config, 0, sizeof(pcm_dma_config_t));
  dma_config.tx_threshold = 32;
  dma_config.tx_panic = 16;
  bcm283x_pcm_configure_dma(true, &dma_config);

  pcm_channel_config_t tx_config;
  tx_config.width = 32;
  tx_config.position = 0;
  bcm283x_pcm_configure_transmit_channels(&tx_config, NULL);

  bcm283x_pcm_clear_fifos();
  return true;
}

static uint8_t raspdif_get_dma_buffer_index(void)
{
  const dma_control_block_t* cur = bcm283x_dma_get_control_block(raspdif.dma_channel);
  for (uint8_t i = 0; i < RASPDIF_BUFFER_COUNT; i++)
  {
    if (cur == &raspdif.control.bus->control_blocks[i])
      return i;
  }
  return 0;
}

static bool raspdif_buffer_samples_ex(raspdif_buffer_t* buffer, spdif_block_t* block, spdif_sample_depth_t bit_depth, int32_t sample_a, int32_t sample_b, bool invalid)
{
  spdif_frame_t* frame = &block->frames[raspdif.frame_index];
  uint32_t idx = raspdif.buffer_pos;

  uint64_t code_a = spdif_build_subframe_ex(&frame->a, raspdif.frame_index == 0 ? spdif_preamble_b : spdif_preamble_m, bit_depth, sample_a, invalid);
  buffer->sample[idx].a.msb = (uint32_t)(code_a >> 32);
  buffer->sample[idx].a.lsb = (uint32_t)code_a;

  uint64_t code_b = spdif_build_subframe_ex(&frame->b, spdif_preamble_w, bit_depth, sample_b, invalid);
  buffer->sample[idx].b.msb = (uint32_t)(code_b >> 32);
  buffer->sample[idx].b.lsb = (uint32_t)code_b;

  raspdif.frame_index = (uint8_t)((raspdif.frame_index + 1) % SPDIF_FRAME_COUNT);
  raspdif.buffer_pos = (idx + 1) % RASPDIF_BUFFER_SIZE;
  return raspdif.buffer_pos == 0;
}

static bool raspdif_buffer_samples(raspdif_buffer_t* buffer, spdif_block_t* block, spdif_sample_depth_t bit_depth, int32_t sample_a, int32_t sample_b)
{
  return raspdif_buffer_samples_ex(buffer, block, bit_depth, sample_a, sample_b, false);
}

static raspdif_buffer_t g_preroll_cache[RASPDIF_BUFFER_COUNT];
static raspdif_buffer_t g_encode_cache;

// ARM64 /dev/mem (O_SYNC) is Device Memory: use aligned 32-bit stores instead of glibc NEON memcpy
static void raspdif_copy_to_dma(raspdif_buffer_t* dma_dst, const raspdif_buffer_t* src)
{
  volatile uint32_t* d = (volatile uint32_t*)dma_dst;
  const uint32_t* s = (const uint32_t*)src;
  size_t words = sizeof(raspdif_buffer_t) / sizeof(uint32_t);
  for (size_t i = 0; i < words; i++)
    d[i] = s[i];
}

static void raspdif_fill_buffer_mem(raspdif_buffer_t* dst, uint8_t slot, spdif_block_t* block, spdif_sample_depth_t depth, bool invalid)
{
  uint8_t fi = (uint8_t)((slot * RASPDIF_BUFFER_SIZE) % SPDIF_FRAME_COUNT);
  for (uint32_t idx = 0; idx < RASPDIF_BUFFER_SIZE; idx++)
  {
    spdif_frame_t* frame = &block->frames[fi];
    uint64_t code_a = spdif_build_subframe_ex(&frame->a, fi == 0 ? spdif_preamble_b : spdif_preamble_m, depth, 0, invalid);
    dst->sample[idx].a.msb = (uint32_t)(code_a >> 32);
    dst->sample[idx].a.lsb = (uint32_t)code_a;

    uint64_t code_b = spdif_build_subframe_ex(&frame->b, spdif_preamble_w, depth, 0, invalid);
    dst->sample[idx].b.msb = (uint32_t)(code_b >> 32);
    dst->sample[idx].b.lsb = (uint32_t)code_b;

    fi = (uint8_t)((fi + 1) % SPDIF_FRAME_COUNT);
  }
}

static void raspdif_fill_silent_slot(uint8_t slot, spdif_block_t* block, spdif_sample_depth_t depth, bool invalid)
{
  raspdif_fill_buffer_mem(&g_preroll_cache[slot], slot, block, depth, invalid);
  raspdif_copy_to_dma(&raspdif.control.virtual->buffers[slot], &g_preroll_cache[slot]);
}

static int32_t raspdif_parse_sample(raspdif_format_t format, const uint8_t* buffer)
{
  if (format == raspdif_format_s16le)
    return (int16_t)((uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8));

  int32_t v = (int32_t)((uint32_t)buffer[0] | ((uint32_t)buffer[1] << 8) | ((uint32_t)buffer[2] << 16));
  if (v & 0x800000)
    v |= ~0xFFFFFF;
  return v;
}

static void raspdif_fill_buffers(uint8_t buffer_index, spdif_block_t* block, spdif_sample_depth_t depth, double sample_rate, bool keep_alive)
{
  if (keep_alive)
    srand((unsigned int)time(NULL));

#define FILL_SAMPLE (keep_alive ? ((rand() % 10) - 5) : 0)

  raspdif_buffer_t* buffer = &raspdif.control.virtual->buffers[buffer_index];
  while (!raspdif_buffer_samples(buffer, block, depth, FILL_SAMPLE, FILL_SAMPLE))
  {
  }
  buffer_index = (uint8_t)((buffer_index + 1) % RASPDIF_BUFFER_COUNT);

  uint8_t fill_count = 0;
  while (fill_count < RASPDIF_BUFFER_COUNT && g_running)
  {
    if (bcm283x_dma_get_control_block(raspdif.dma_channel) == &raspdif.control.bus->control_blocks[buffer_index])
    {
      microsleep(1e6 * (RASPDIF_BUFFER_SIZE / sample_rate));
      continue;
    }

    buffer = &raspdif.control.virtual->buffers[buffer_index];
    while (!raspdif_buffer_samples(buffer, block, depth, FILL_SAMPLE, FILL_SAMPLE))
    {
    }
    buffer_index = (uint8_t)((buffer_index + 1) % RASPDIF_BUFFER_COUNT);
    fill_count++;
  }
#undef FILL_SAMPLE
}

/* ==================== ALSA snd-aloop Auto-Rate Engine ==================== */

typedef struct aloop_state_t
{
  bool active;
  unsigned int rate;
  snd_pcm_format_t format;
  unsigned int channels;
} aloop_state_t;

static int64_t monotonic_ms(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * 1000LL + (int64_t)(ts.tv_nsec / 1000000L);
}

static void aloop_parse_device(const char* spec, char* ctl_name, size_t ctl_sz,
                               char* pcm_name, size_t pcm_sz,
                               unsigned int* device, unsigned int* subdevice)
{
  char card[64] = "Loopback";
  *device = 1;
  *subdevice = 0;

  const char* p = spec;
  if (strncmp(p, "plughw:", 7) == 0)
    p += 7;
  else if (strncmp(p, "hw:", 3) == 0)
    p += 3;

  const char* comma1 = strchr(p, ',');
  if (comma1 == NULL)
  {
    snprintf(card, sizeof(card), "%s", p);
  }
  else
  {
    size_t len = (size_t)(comma1 - p);
    if (len >= sizeof(card))
      len = sizeof(card) - 1;
    memcpy(card, p, len);
    card[len] = '\0';

    char* end = NULL;
    long d = strtol(comma1 + 1, &end, 10);
    if (end != comma1 + 1 && d >= 0)
      *device = (unsigned int)d;
    if (end && *end == ',')
    {
      char* end2 = NULL;
      long s = strtol(end + 1, &end2, 10);
      if (end2 != end + 1 && s >= 0)
        *subdevice = (unsigned int)s;
    }
  }

  snprintf(ctl_name, ctl_sz, "hw:%s", card);
  snprintf(pcm_name, pcm_sz, "hw:%s,%u,%u", card, *device, *subdevice);
}

static int aloop_ctl_read_bool(snd_ctl_t* ctl, unsigned int dev, unsigned int subdev, const char* name, bool* out)
{
  snd_ctl_elem_id_t* id;
  snd_ctl_elem_value_t* val;
  snd_ctl_elem_id_alloca(&id);
  snd_ctl_elem_value_alloca(&val);
  snd_ctl_elem_id_set_interface(id, SND_CTL_ELEM_IFACE_PCM);
  snd_ctl_elem_id_set_device(id, dev);
  snd_ctl_elem_id_set_subdevice(id, subdev);
  snd_ctl_elem_id_set_name(id, name);
  snd_ctl_elem_value_set_id(val, id);
  int err = snd_ctl_elem_read(ctl, val);
  if (err < 0)
    return err;
  *out = snd_ctl_elem_value_get_boolean(val, 0) != 0;
  return 0;
}

static int aloop_ctl_read_int(snd_ctl_t* ctl, unsigned int dev, unsigned int subdev, const char* name, long* out)
{
  snd_ctl_elem_id_t* id;
  snd_ctl_elem_value_t* val;
  snd_ctl_elem_id_alloca(&id);
  snd_ctl_elem_value_alloca(&val);
  snd_ctl_elem_id_set_interface(id, SND_CTL_ELEM_IFACE_PCM);
  snd_ctl_elem_id_set_device(id, dev);
  snd_ctl_elem_id_set_subdevice(id, subdev);
  snd_ctl_elem_id_set_name(id, name);
  snd_ctl_elem_value_set_id(val, id);
  int err = snd_ctl_elem_read(ctl, val);
  if (err < 0)
    return err;
  *out = snd_ctl_elem_value_get_integer(val, 0);
  return 0;
}

static int aloop_ctl_write_bool(snd_ctl_t* ctl, unsigned int dev, unsigned int subdev, const char* name, bool v)
{
  snd_ctl_elem_id_t* id;
  snd_ctl_elem_value_t* val;
  snd_ctl_elem_id_alloca(&id);
  snd_ctl_elem_value_alloca(&val);
  snd_ctl_elem_id_set_interface(id, SND_CTL_ELEM_IFACE_PCM);
  snd_ctl_elem_id_set_device(id, dev);
  snd_ctl_elem_id_set_subdevice(id, subdev);
  snd_ctl_elem_id_set_name(id, name);
  snd_ctl_elem_value_set_id(val, id);
  snd_ctl_elem_value_set_boolean(val, 0, v ? 1 : 0);
  return snd_ctl_elem_write(ctl, val);
}

static int aloop_ctl_write_int(snd_ctl_t* ctl, unsigned int dev, unsigned int subdev, const char* name, long v)
{
  snd_ctl_elem_id_t* id;
  snd_ctl_elem_value_t* val;
  snd_ctl_elem_id_alloca(&id);
  snd_ctl_elem_value_alloca(&val);
  snd_ctl_elem_id_set_interface(id, SND_CTL_ELEM_IFACE_PCM);
  snd_ctl_elem_id_set_device(id, dev);
  snd_ctl_elem_id_set_subdevice(id, subdev);
  snd_ctl_elem_id_set_name(id, name);
  snd_ctl_elem_value_set_id(val, id);
  snd_ctl_elem_value_set_integer(val, 0, v);
  return snd_ctl_elem_write(ctl, val);
}

static int aloop_read_state(snd_ctl_t* ctl, unsigned int dev, unsigned int subdev, aloop_state_t* st)
{
  bool active = false;
  long rate = 0;
  long fmt = 0;
  long ch = 0;

  int err = aloop_ctl_read_bool(ctl, dev, subdev, "PCM Slave Active", &active);
  if (err < 0)
    return err;
  err = aloop_ctl_read_int(ctl, dev, subdev, "PCM Slave Rate", &rate);
  if (err < 0)
    return err;
  err = aloop_ctl_read_int(ctl, dev, subdev, "PCM Slave Format", &fmt);
  if (err < 0)
    return err;
  err = aloop_ctl_read_int(ctl, dev, subdev, "PCM Slave Channels", &ch);
  if (err < 0)
    return err;

  st->active = active;
  st->rate = (rate > 0) ? (unsigned int)rate : 0;
  st->format = (snd_pcm_format_t)fmt;
  st->channels = (ch > 0) ? (unsigned int)ch : 0;
  return 0;
}

static bool aloop_drain_ctl_events(snd_ctl_t* ctl)
{
  bool got = false;
  snd_ctl_event_t* ev;
  snd_ctl_event_alloca(&ev);
  while (snd_ctl_read(ctl, ev) > 0)
    got = true;
  return got;
}

static bool aloop_format_supported_native(snd_pcm_format_t fmt, size_t* sample_bytes, spdif_sample_depth_t* depth)
{
  switch (fmt)
  {
    case SND_PCM_FORMAT_S16_LE:
      *sample_bytes = 2;
      *depth = spdif_sample_depth_16;
      return true;
    case SND_PCM_FORMAT_S24_3LE:
      *sample_bytes = 3;
      *depth = spdif_sample_depth_24;
      return true;
    case SND_PCM_FORMAT_S24_LE:
    case SND_PCM_FORMAT_S32_LE:
    case SND_PCM_FORMAT_FLOAT_LE:
      *sample_bytes = 4;
      *depth = spdif_sample_depth_24;
      return true;
    default:
      return false;
  }
}

static int32_t aloop_parse_sample(snd_pcm_format_t fmt, const uint8_t* p)
{
  switch (fmt)
  {
    case SND_PCM_FORMAT_S16_LE:
      return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));

    case SND_PCM_FORMAT_S24_3LE:
    case SND_PCM_FORMAT_S24_LE:
    {
      int32_t v = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16));
      if (v & 0x800000)
        v |= ~0xFFFFFF;
      return v;
    }

    case SND_PCM_FORMAT_S32_LE:
    {
      int32_t v = (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
      return v >> 8;
    }

    case SND_PCM_FORMAT_FLOAT_LE:
    {
      float f = 0.0f;
      memcpy(&f, p, sizeof(float));
      if (f > 1.0f)
        f = 1.0f;
      else if (f < -1.0f)
        f = -1.0f;
      return (int32_t)lrintf(f * 8388607.0f);
    }

    default:
      return 0;
  }
}

static bool aloop_state_changed(const aloop_state_t* a, const aloop_state_t* b)
{
  if (a->active != b->active)
    return true;
  if (!b->active)
    return false;
  return b->rate != a->rate || b->format != a->format || b->channels != a->channels;
}

static bool aloop_wait_preroll(snd_ctl_t* ctl, unsigned int dev, unsigned int subdev,
                               const aloop_state_t* expected, int duration_ms)
{
  int64_t deadline = monotonic_ms() + duration_ms;
  while (g_running)
  {
    int64_t rem = deadline - monotonic_ms();
    if (rem <= 0)
      return true;

    struct pollfd pfds[8];
    int nfds = snd_ctl_poll_descriptors_count(ctl);
    if (nfds > 0 && nfds <= 8)
    {
      snd_ctl_poll_descriptors(ctl, pfds, (unsigned int)nfds);
      int pr = poll(pfds, (nfds_t)nfds, (int)rem);
      if (pr < 0)
      {
        if (errno == EINTR)
          continue;
        return false;
      }
      if (pr > 0)
      {
        unsigned short revents = 0;
        if (snd_ctl_poll_descriptors_revents(ctl, pfds, (unsigned int)nfds, &revents) == 0 && (revents & POLLIN))
        {
          aloop_drain_ctl_events(ctl);
          if (expected != NULL)
          {
            aloop_state_t cur;
            if (aloop_read_state(ctl, dev, subdev, &cur) == 0 && aloop_state_changed(expected, &cur))
              return false;
          }
        }
      }
    }
    else
    {
      microsleep(5000);
    }
  }
  return false;
}

/* Seamlessly overwrite all 3 live DMA buffers behind the active DMA slot without stopping the carrier */
static bool raspdif_transition_live_buffers(
    snd_ctl_t* ctl, unsigned int dev, unsigned int subdev,
    const aloop_state_t* expected,
    spdif_block_t* block, spdif_sample_depth_t depth, bool invalid)
{
  uint8_t d0 = raspdif_get_dma_buffer_index();
  raspdif_fill_silent_slot((uint8_t)((d0 + 1) % RASPDIF_BUFFER_COUNT), block, depth, invalid);
  raspdif_fill_silent_slot((uint8_t)((d0 + 2) % RASPDIF_BUFFER_COUNT), block, depth, invalid);

  while (g_running && bcm283x_dma_get_control_block(raspdif.dma_channel) == &raspdif.control.bus->control_blocks[d0])
  {
    if (expected != NULL)
    {
      if (!aloop_wait_preroll(ctl, dev, subdev, expected, 5))
        return false;
    }
    else
    {
      microsleep(5000);
    }
  }

  if (!g_running)
    return false;

  raspdif_fill_silent_slot(d0, block, depth, invalid);
  return true;
}

/* Lock (or re-lock) S/PDIF carrier to target rate/depth with validity=1 hardware mute preroll, ending on validity=0 digital zero */
static bool raspdif_lock_carrier(
    snd_ctl_t* ctl, unsigned int dev, unsigned int subdev,
    const aloop_state_t* expected,
    unsigned int rate, spdif_sample_depth_t depth,
    spdif_block_t* block,
    bool* carrier_active, unsigned int* carrier_rate, spdif_sample_depth_t* carrier_depth)
{
  // If switching away from an existing locked carrier, mute receiver via validity=1 BEFORE cutting old clock
  if (*carrier_active)
  {
    raspdif_transition_live_buffers(ctl, dev, subdev, expected, block, *carrier_depth, true);
    if (!g_running)
      return false;
    if (expected != NULL)
    {
      aloop_state_t cur;
      if (aloop_read_state(ctl, dev, subdev, &cur) == 0 && aloop_state_changed(expected, &cur))
        return false;
    }
  }

  // Pre-encode all 3 new-rate muted preroll buffers in cached RAM BEFORE touching the running clock
  spdif_block_t new_block;
  memset(&new_block, 0, sizeof(new_block));
  spdif_populate_channel_status(&new_block, (double)rate, depth);
  for (uint8_t b = 0; b < RASPDIF_BUFFER_COUNT; b++)
    raspdif_fill_buffer_mem(&g_preroll_cache[b], b, &new_block, depth, true);

  *block = new_block;

  // Fast clock/PCM switchover (~0.25 ms gap): copy buffer 0, start DMA+TX immediately, then copy buffers 1 & 2
  if (!raspdif_stream_configure((double)rate))
  {
    *carrier_active = false;
    return false;
  }

  raspdif_copy_to_dma(&raspdif.control.virtual->buffers[0], &g_preroll_cache[0]);
  bcm283x_dma_enable(raspdif.dma_channel, true);
  microsleep(100);
  bcm283x_pcm_enable(true, false);

  for (uint8_t b = 1; b < RASPDIF_BUFFER_COUNT; b++)
    raspdif_copy_to_dma(&raspdif.control.virtual->buffers[b], &g_preroll_cache[b]);
  raspdif.stream_running = true;
  *carrier_active = true;
  *carrier_rate = rate;
  *carrier_depth = depth;

  if (!aloop_wait_preroll(ctl, dev, subdev, expected, ALOOP_PREROLL_MS))
    return false;

  // Flip validity 1 -> 0 cleanly on pure digital zero so receiver unmutes onto silence
  return raspdif_transition_live_buffers(ctl, dev, subdev, expected, block, depth, false);
}

static int aloop_open_capture(const char* pcm_name, const aloop_state_t* st,
                              snd_pcm_t** out_pcm, snd_pcm_format_t* out_fmt,
                              unsigned int* out_ch, size_t* out_sample_bytes,
                              spdif_sample_depth_t* out_depth)
{
  char open_name[128];
  snd_pcm_format_t req_fmt = st->format;
  unsigned int req_ch = st->channels;
  size_t sbytes = 2;
  spdif_sample_depth_t depth = spdif_sample_depth_16;

  if (aloop_format_supported_native(st->format, &sbytes, &depth))
  {
    snprintf(open_name, sizeof(open_name), "%s", pcm_name);
  }
  else
  {
    snprintf(open_name, sizeof(open_name), "plug:%s", pcm_name);
    req_fmt = SND_PCM_FORMAT_S16_LE;
    req_ch = 2;
    sbytes = 2;
    depth = spdif_sample_depth_16;
  }

  snd_pcm_t* pcm = NULL;
  int err = snd_pcm_open(&pcm, open_name, SND_PCM_STREAM_CAPTURE, SND_PCM_NONBLOCK);
  if (err < 0)
  {
    LOGW(TAG, "snd_pcm_open(%s) failed: %s.", open_name, snd_strerror(err));
    return err;
  }

  snd_pcm_hw_params_t* hw;
  snd_pcm_hw_params_alloca(&hw);
  if ((err = snd_pcm_hw_params_any(pcm, hw)) < 0 ||
      (err = snd_pcm_hw_params_set_access(pcm, hw, SND_PCM_ACCESS_RW_INTERLEAVED)) < 0 ||
      (err = snd_pcm_hw_params_set_format(pcm, hw, req_fmt)) < 0 ||
      (err = snd_pcm_hw_params_set_channels(pcm, hw, req_ch)) < 0)
  {
    LOGW(TAG, "ALSA hw_params setup failed (%s, %u Hz, %s, %u ch): %s.",
         open_name, st->rate, snd_pcm_format_name(req_fmt), req_ch, snd_strerror(err));
    snd_pcm_close(pcm);
    return err;
  }

  unsigned int actual_rate = st->rate;
  if ((err = snd_pcm_hw_params_set_rate_near(pcm, hw, &actual_rate, 0)) < 0)
  {
    LOGW(TAG, "ALSA set_rate(%u) failed: %s.", st->rate, snd_strerror(err));
    snd_pcm_close(pcm);
    return err;
  }

  snd_pcm_uframes_t period = 512;
  snd_pcm_uframes_t buffer_frames = 16384;
  snd_pcm_hw_params_set_period_size_near(pcm, hw, &period, 0);
  snd_pcm_hw_params_set_buffer_size_near(pcm, hw, &buffer_frames);

  if ((err = snd_pcm_hw_params(pcm, hw)) < 0 ||
      (err = snd_pcm_prepare(pcm)) < 0 ||
      (err = snd_pcm_start(pcm)) < 0)
  {
    LOGW(TAG, "ALSA hw_params/start failed: %s.", snd_strerror(err));
    snd_pcm_close(pcm);
    return err;
  }

  *out_pcm = pcm;
  *out_fmt = req_fmt;
  *out_ch = req_ch;
  *out_sample_bytes = sbytes;
  *out_depth = depth;
  return 0;
}

static int aloop_read_raw_buffer(
    snd_pcm_t* pcm,
    snd_ctl_t* ctl,
    unsigned int dev,
    unsigned int subdev,
    const aloop_state_t* expected,
    unsigned int capture_ch,
    size_t sample_bytes,
    uint8_t* raw_buf)
{
  size_t frame_bytes = sample_bytes * capture_ch;
  size_t frames_got = 0;

  int pcm_nfds = snd_pcm_poll_descriptors_count(pcm);
  int ctl_nfds = snd_ctl_poll_descriptors_count(ctl);
  if (pcm_nfds < 0 || ctl_nfds < 0 || pcm_nfds + ctl_nfds > 16)
    return -1;

  struct pollfd pfds[16];

  while (g_running && frames_got < RASPDIF_BUFFER_SIZE)
  {
    snd_pcm_sframes_t n = snd_pcm_readi(
        pcm,
        raw_buf + frames_got * frame_bytes,
        RASPDIF_BUFFER_SIZE - frames_got);

    if (n > 0)
    {
      frames_got += (size_t)n;
      continue;
    }

    if (n == -EAGAIN)
    {
      snd_pcm_poll_descriptors(pcm, pfds, (unsigned int)pcm_nfds);
      snd_ctl_poll_descriptors(ctl, pfds + pcm_nfds, (unsigned int)ctl_nfds);

      int pr = poll(pfds, (nfds_t)(pcm_nfds + ctl_nfds), 100);
      if (pr < 0)
      {
        if (errno == EINTR)
          continue;
        return -1;
      }

      bool check_ctl = (pr == 0);
      if (pr > 0)
      {
        unsigned short revents = 0;
        if (snd_ctl_poll_descriptors_revents(ctl, pfds + pcm_nfds, (unsigned int)ctl_nfds, &revents) == 0 && (revents & POLLIN))
        {
          aloop_drain_ctl_events(ctl);
          check_ctl = true;
        }
      }

      if (check_ctl)
      {
        aloop_state_t cur;
        if (aloop_read_state(ctl, dev, subdev, &cur) == 0 && aloop_state_changed(expected, &cur))
          return 0;
      }
      continue;
    }

    if (n == -EPIPE || n == -ESTRPIPE)
    {
      aloop_drain_ctl_events(ctl);
      aloop_state_t cur;
      if (aloop_read_state(ctl, dev, subdev, &cur) == 0 && aloop_state_changed(expected, &cur))
        return 0;

      LOGW(TAG, "ALSA capture recover (%s).", snd_strerror((int)n));
      if (snd_pcm_recover(pcm, (int)n, 1) < 0)
        return 0;
      continue;
    }

    if (n < 0)
    {
      LOGW(TAG, "ALSA read error: %s.", snd_strerror((int)n));
      return 0;
    }
  }

  return g_running ? 1 : -1;
}

static void aloop_encode_raw_buffer(
    const uint8_t* raw_buf,
    snd_pcm_format_t capture_fmt,
    unsigned int capture_ch,
    size_t sample_bytes,
    spdif_sample_depth_t depth,
    raspdif_buffer_t* dma_buf,
    spdif_block_t* block,
    uint32_t* fade_pos,
    uint32_t fade_total)
{
  size_t frame_bytes = sample_bytes * capture_ch;
  for (size_t i = 0; i < RASPDIF_BUFFER_SIZE; i++)
  {
    const uint8_t* fp = raw_buf + i * frame_bytes;
    int32_t sample_a = aloop_parse_sample(capture_fmt, fp);
    int32_t sample_b = (capture_ch >= 2) ? aloop_parse_sample(capture_fmt, fp + sample_bytes) : sample_a;

    if (*fade_pos < fade_total)
    {
      if (*fade_pos == 0 && sample_a == 0 && sample_b == 0)
      {
        // Wait for first non-zero audio sample before starting fade-in
      }
      else
      {
        uint32_t pos = (*fade_pos)++;
        sample_a = (int32_t)(((int64_t)sample_a * (int64_t)pos) / (int64_t)fade_total);
        sample_b = (int32_t)(((int64_t)sample_b * (int64_t)pos) / (int64_t)fade_total);
      }
    }

    raspdif_buffer_samples(dma_buf, block, depth, sample_a, sample_b);
  }
}

static int run_alsa_loop(const char* alsa_spec, bool disable_on_idle, unsigned int idle_rate)
{
  char ctl_name[80];
  char pcm_name[96];
  unsigned int dev = 1;
  unsigned int subdev = 0;
  aloop_parse_device(alsa_spec, ctl_name, sizeof(ctl_name), pcm_name, sizeof(pcm_name), &dev, &subdev);

  snd_ctl_t* ctl = NULL;
  int err = snd_ctl_open(&ctl, ctl_name, SND_CTL_NONBLOCK);
  if (err < 0)
    LOGF(TAG, "Unable to open ALSA control '%s': %s.", ctl_name, snd_strerror(err));

  if ((err = snd_ctl_subscribe_events(ctl, 1)) < 0)
    LOGW(TAG, "Unable to subscribe ALSA control events: %s.", snd_strerror(err));

  if ((err = aloop_ctl_write_bool(ctl, dev, subdev, "PCM Notify", true)) < 0)
    LOGW(TAG, "Unable to enable 'PCM Notify' on %s (dev=%u, subdev=%u): %s.", ctl_name, dev, subdev, snd_strerror(err));

  LOGI(TAG, "ALSA auto-rate mode ready on %s (ctl=%s, dev=%u, subdev=%u, idle-carrier=%s).",
       pcm_name, ctl_name, dev, subdev, disable_on_idle ? "off (-d)" : "digital-zero lock");

  spdif_block_t block;
  memset(&block, 0, sizeof(block));

  bool carrier_active = false;
  unsigned int carrier_rate = 0;
  spdif_sample_depth_t carrier_depth = spdif_sample_depth_16;

  while (g_running)
  {
    aloop_drain_ctl_events(ctl);

    aloop_state_t st;
    if (aloop_read_state(ctl, dev, subdev, &st) < 0)
    {
      microsleep(50000);
      continue;
    }

    if (!st.active || st.rate < 22050 || st.rate > 192000 || st.channels < 1)
    {
      // DVD-player mode (default): keep S/PDIF carrier locked with pure digital zero while idle
      if (!disable_on_idle && !carrier_active)
      {
        aloop_state_t idle_expected = {0};
        idle_expected.active = false;
        LOGI(TAG, "Idle: locking S/PDIF carrier at %u Hz (digital zero).", idle_rate);
        raspdif_lock_carrier(
            ctl, dev, subdev, &idle_expected,
            idle_rate, spdif_sample_depth_16,
            &block, &carrier_active, &carrier_rate, &carrier_depth);
        // Re-check immediately in case playback started during initial idle lock
        continue;
      }

      struct pollfd pfds[8];
      int nfds = snd_ctl_poll_descriptors_count(ctl);
      if (nfds > 0 && nfds <= 8)
      {
        snd_ctl_poll_descriptors(ctl, pfds, (unsigned int)nfds);
        poll(pfds, (nfds_t)nfds, 500);
      }
      else
      {
        microsleep(50000);
      }
      continue;
    }

    // Active playback detected!
    size_t dummy_bytes = 2;
    spdif_sample_depth_t target_depth = spdif_sample_depth_16;
    if (!aloop_format_supported_native(st.format, &dummy_bytes, &target_depth))
      target_depth = spdif_sample_depth_16;

    // 1) Re-lock carrier ONLY if carrier is off or sample rate / bit depth changed
    if (!carrier_active || carrier_rate != st.rate || carrier_depth != target_depth)
    {
      LOGI(TAG, "Stream active: %u Hz, %s, %u ch -> locking S/PDIF %u-bit (preroll %d ms).",
           st.rate, snd_pcm_format_name(st.format), st.channels,
           (target_depth == spdif_sample_depth_24) ? 24U : 16U, ALOOP_PREROLL_MS);

      if (!raspdif_lock_carrier(
              ctl, dev, subdev, &st,
              st.rate, target_depth,
              &block, &carrier_active, &carrier_rate, &carrier_depth))
      {
        if (disable_on_idle && carrier_active)
        {
          raspdif_stream_stop();
          carrier_active = false;
        }
        else if (carrier_active)
        {
          raspdif_transition_live_buffers(ctl, dev, subdev, NULL, &block, carrier_depth, false);
        }
        LOGD(TAG, "Stream stopped/changed during carrier lock.");
        continue;
      }
    }
    else
    {
      LOGI(TAG, "Stream active: %u Hz, %s, %u ch -> S/PDIF %u-bit (already locked, instant start).",
           st.rate, snd_pcm_format_name(st.format), st.channels,
           (target_depth == spdif_sample_depth_24) ? 24U : 16U);
    }

    // 2) Open ALSA capture (fresh stream, zero stale queued audio)
    snd_pcm_t* pcm = NULL;
    snd_pcm_format_t cap_fmt = SND_PCM_FORMAT_S16_LE;
    unsigned int cap_ch = 2;
    size_t sample_bytes = 2;
    spdif_sample_depth_t depth = target_depth;

    if (aloop_open_capture(pcm_name, &st, &pcm, &cap_fmt, &cap_ch, &sample_bytes, &depth) < 0)
    {
      microsleep(50000);
      continue;
    }

    uint8_t* raw_buf = (uint8_t*)malloc(RASPDIF_BUFFER_SIZE * sample_bytes * cap_ch);
    if (raw_buf == NULL)
    {
      snd_pcm_close(pcm);
      raspdif_stream_stop();
      LOGF(TAG, "Out of memory allocating ALSA capture buffer.");
    }

    // Reset snd-aloop rate shift to nominal 100000 (1.00000x) at stream start
    long current_shift = 100000L;
    aloop_ctl_write_int(ctl, dev, subdev, "PCM Rate Shift 100000", current_shift);
    double pll_integral = 0.0;
    int64_t avail_sum = 0;
    int avail_cnt = 0;
    bool pll_initialized = false;

    // 3) Read first buffer while DMA plays digital zero, then encode into safe upcoming slot
    uint32_t fade_total = (st.rate * ALOOP_FADE_IN_MS) / 1000U;
    uint32_t fade_pos = 0;

    int rc = aloop_read_raw_buffer(pcm, ctl, dev, subdev, &st, cap_ch, sample_bytes, raw_buf);
    if (rc == 1)
    {
      uint8_t dma_idx = raspdif_get_dma_buffer_index();
      uint8_t buffer_index = (uint8_t)((dma_idx + 2) % RASPDIF_BUFFER_COUNT);
      raspdif.frame_index = (uint8_t)((buffer_index * RASPDIF_BUFFER_SIZE) % SPDIF_FRAME_COUNT);
      raspdif.buffer_pos = 0;

      aloop_encode_raw_buffer(
          raw_buf, cap_fmt, cap_ch, sample_bytes, depth,
          &g_encode_cache, &block,
          &fade_pos, fade_total);
      raspdif_copy_to_dma(&raspdif.control.virtual->buffers[buffer_index], &g_encode_cache);

      buffer_index = (uint8_t)((buffer_index + 1) % RASPDIF_BUFFER_COUNT);

      // 4) Steady-state bit-perfect streaming loop with snd-aloop clock-drift PLL & DMA collision guard
      while (g_running)
      {
        bool changed = false;
        while (g_running && bcm283x_dma_get_control_block(raspdif.dma_channel) == &raspdif.control.bus->control_blocks[buffer_index])
        {
          struct pollfd pfds[8];
          int nfds = snd_ctl_poll_descriptors_count(ctl);
          if (nfds > 0 && nfds <= 8)
          {
            snd_ctl_poll_descriptors(ctl, pfds, (unsigned int)nfds);
            int pr = poll(pfds, (nfds_t)nfds, 5);
            if (pr > 0)
            {
              unsigned short revents = 0;
              if (snd_ctl_poll_descriptors_revents(ctl, pfds, (unsigned int)nfds, &revents) == 0 && (revents & POLLIN))
              {
                aloop_drain_ctl_events(ctl);
                aloop_state_t cur;
                if (aloop_read_state(ctl, dev, subdev, &cur) == 0 && aloop_state_changed(&st, &cur))
                {
                  changed = true;
                  break;
                }
              }
            }
          }
          else
          {
            microsleep(5000);
          }
        }

        if (!g_running || changed)
          break;

        // Measure ALSA capture fill level and gently discipline snd-aloop timer to Pi PCM hardware clock
        snd_pcm_sframes_t av = snd_pcm_avail(pcm);
        if (av >= 0)
        {
          avail_sum += av;
          avail_cnt++;
          if (avail_cnt >= 20)
          {
            double avg_avail = (double)avail_sum / (double)avail_cnt;
            avail_sum = 0;
            avail_cnt = 0;
            // In Linux aloop.c: byte_pos = (100000 * x) / (HZ * rate_shift)
            // avg_avail > 4096 (aloop too fast) -> shift > 100000 (slower)
            // avg_avail < 4096 (aloop too slow) -> shift < 100000 (faster)
            double err = (avg_avail - 4096.0) / 4096.0;
            pll_integral += err * 0.05;
            if (pll_integral > 150.0)
              pll_integral = 150.0;
            else if (pll_integral < -150.0)
              pll_integral = -150.0;
            long desired_shift = 100000L + (long)llround(err * 50.0 + pll_integral);
            if (desired_shift < 99800L)
              desired_shift = 99800L;
            else if (desired_shift > 100200L)
              desired_shift = 100200L;
            if (desired_shift != current_shift)
            {
              if (aloop_ctl_write_int(ctl, dev, subdev, "PCM Rate Shift 100000", desired_shift) == 0)
              {
                long prev_shift = current_shift;
                current_shift = desired_shift;
                if (pll_initialized && (desired_shift - prev_shift <= -10))
                  LOGW(TAG, "ALSA PLL sudden drop: avg_avail=%.0f -> rate_shift=%ld (was %ld)", avg_avail, current_shift, prev_shift);
                else
                  LOGD(TAG, "ALSA PLL: avg_avail=%.0f -> rate_shift=%ld", avg_avail, current_shift);
              }
            }
            pll_initialized = true;
          }
        }

        rc = aloop_read_raw_buffer(pcm, ctl, dev, subdev, &st, cap_ch, sample_bytes, raw_buf);
        if (rc != 1)
          break;

        // DMA collision guard: never overwrite the buffer currently transmitted by DMA!
        uint8_t dma_now = raspdif_get_dma_buffer_index();
        if (dma_now == buffer_index)
        {
          buffer_index = (uint8_t)((dma_now + 2) % RASPDIF_BUFFER_COUNT);
          LOGW(TAG, "DMA resync after stall -> jumped to safe buffer slot %u.", buffer_index);
        }

        raspdif.frame_index = (uint8_t)((buffer_index * RASPDIF_BUFFER_SIZE) % SPDIF_FRAME_COUNT);
        raspdif.buffer_pos = 0;

        aloop_encode_raw_buffer(
            raw_buf, cap_fmt, cap_ch, sample_bytes, depth,
            &g_encode_cache, &block,
            &fade_pos, fade_total);
        raspdif_copy_to_dma(&raspdif.control.virtual->buffers[buffer_index], &g_encode_cache);

        buffer_index = (uint8_t)((buffer_index + 1) % RASPDIF_BUFFER_COUNT);
      }
    }

    // Release hw:Loopback,1,0 FIRST and restore nominal rate shift
    snd_pcm_close(pcm);
    aloop_ctl_write_int(ctl, dev, subdev, "PCM Rate Shift 100000", 100000L);
    free(raw_buf);

    if (disable_on_idle || !g_running)
    {
      raspdif_stream_stop();
      carrier_active = false;
      LOGI(TAG, "Stream stopped -> S/PDIF output off.");
    }
    else
    {
      // Keep S/PDIF carrier locked with pure digital zero (DVD-player behavior)
      raspdif_transition_live_buffers(ctl, dev, subdev, NULL, &block, carrier_depth, false);
      LOGI(TAG, "Stream stopped -> S/PDIF locked on digital zero (%u Hz).", carrier_rate);
    }
  }

  aloop_ctl_write_bool(ctl, dev, subdev, "PCM Notify", false);
  snd_ctl_close(ctl);
  return 0;
}

/* ==================== Signals & Entry Point ==================== */

static void graceful_signal_handler(int signal)
{
  (void)signal;
  g_running = 0;
}

static void fatal_signal_handler(int signal)
{
  LOGW(TAG, "Received fatal signal %s (%d).", strsignal(signal), signal);
  raspdif_shutdown();
  _exit(EXIT_FAILURE);
}

static void register_signal_handler(void)
{
  struct sigaction sa_graceful;
  memset(&sa_graceful, 0, sizeof(sa_graceful));
  sa_graceful.sa_handler = &graceful_signal_handler;
  sigaction(SIGHUP, &sa_graceful, NULL);
  sigaction(SIGINT, &sa_graceful, NULL);
  sigaction(SIGQUIT, &sa_graceful, NULL);
  sigaction(SIGTERM, &sa_graceful, NULL);

  struct sigaction sa_fatal;
  memset(&sa_fatal, 0, sizeof(sa_fatal));
  sa_fatal.sa_handler = &fatal_signal_handler;
  sigaction(SIGILL, &sa_fatal, NULL);
  sigaction(SIGABRT, &sa_fatal, NULL);
  sigaction(SIGFPE, &sa_fatal, NULL);
  sigaction(SIGSEGV, &sa_fatal, NULL);
  sigaction(SIGBUS, &sa_fatal, NULL);

  signal(SIGPIPE, SIG_IGN);
}

int main(int argc, char* argv[])
{
  setvbuf(stdout, NULL, _IOLBF, 0);
  setvbuf(stderr, NULL, _IOLBF, 0);
  raspdif_arguments_t arguments;
  memset(&arguments, 0, sizeof(raspdif_arguments_t));
  arguments.sample_rate = RASPDIF_DEFAULT_SAMPLE_RATE;
  arguments.format = RASPDIF_DEFAULT_FORMAT;
  arguments.keep_alive = true;
  arguments.dma_channel = -1;

  struct argp argp = {options, parse_opt, NULL, NULL};
  argp_parse(&argp, argc, argv, 0, 0, &arguments);

  register_signal_handler();

  if (arguments.verbose)
    log_set_level(log_level_debug);

  g_clock_ppm = arguments.clock_ppm;
  if (g_clock_ppm != 0.0)
    LOGI(TAG, "Quartz clock calibration active: %+.1f ppm.", g_clock_ppm);

#ifdef TARGET_64BIT
  LOGW(TAG, "64 bit support is experimental. Please report any issues.");
#endif

  bool is_pi4 = bcm283x_is_model_pi4();
  if (is_pi4 && arguments.dma_channel > dma_channel_10)
    LOGF(TAG, "DMA channel %d is a DMA4 channel on the Pi 4 and not supported.", arguments.dma_channel);

  dma_channel_t dma_channel;
  if (arguments.dma_channel >= 0)
    dma_channel = (dma_channel_t)arguments.dma_channel;
  else
    dma_channel = is_pi4 ? dma_channel_10 : dma_channel_13;

  raspdif_hw_init(dma_channel);

  if (arguments.alsa_device != NULL)
  {
    unsigned int idle_rate = arguments.rate_specified ? (unsigned int)(arguments.sample_rate + 0.5) : ALOOP_DEFAULT_IDLE_RATE;
    if (idle_rate < 22050 || idle_rate > 192000)
      idle_rate = ALOOP_DEFAULT_IDLE_RATE;
    int ret = run_alsa_loop(arguments.alsa_device, arguments.pcm_disable, idle_rate);
    raspdif_shutdown();
    return ret;
  }

  /* Legacy file / stdin mode (100% backwards-compatible) */
  spdif_sample_depth_t depth = (arguments.format == raspdif_format_s24le) ? spdif_sample_depth_24 : spdif_sample_depth_16;
  spdif_block_t block;
  memset(&block, 0, sizeof(block));
  spdif_populate_channel_status(&block, arguments.sample_rate, depth);

  if (!raspdif_stream_configure(arguments.sample_rate))
    LOGF(TAG, "Failed to configure PCM clock for %g Hz.", arguments.sample_rate);

  FILE* file = NULL;
  if (arguments.file)
    file = fopen(arguments.file, "r+b");
  else
    file = freopen(NULL, "rb", stdin);

  if (file == NULL)
    LOGF(TAG, "Unable to open file. Error: %s.", strerror(errno));

  LOGI(TAG, "Estimated latency: %g seconds.", (RASPDIF_BUFFER_COUNT - 1) * (RASPDIF_BUFFER_SIZE / arguments.sample_rate));
  LOGI(TAG, "Waiting for data...");

  uint8_t sample_size = (arguments.format == raspdif_format_s24le) ? 3 : sizeof(int16_t);
  uint8_t buffer_index = 0;
  uint8_t samples[2 * sizeof(int32_t)] = {0};

  while (g_running && fread(samples, sample_size, 2, file) == 2 && buffer_index < RASPDIF_BUFFER_COUNT)
  {
    int32_t sample_a = raspdif_parse_sample(arguments.format, &samples[0]);
    int32_t sample_b = raspdif_parse_sample(arguments.format, &samples[sample_size]);
    raspdif_buffer_t* buffer = &raspdif.control.virtual->buffers[buffer_index];
    if (raspdif_buffer_samples(buffer, &block, depth, sample_a, sample_b))
      buffer_index++;
  }

  if (g_running)
  {
    LOGI(TAG, "Transmitting...");
    bcm283x_dma_enable(raspdif.dma_channel, true);
    microsleep(500);
    bcm283x_pcm_enable(true, false);
    raspdif.stream_running = true;

    fcntl(fileno(file), F_SETFL, O_NONBLOCK);
    buffer_index = 0;

    while (g_running && !feof(file))
    {
      if (bcm283x_dma_get_control_block(raspdif.dma_channel) == &raspdif.control.bus->control_blocks[buffer_index])
      {
        microsleep(1e6 * (RASPDIF_BUFFER_SIZE / arguments.sample_rate));
        continue;
      }

      if (fread(samples, sample_size, 2, file) != 2 && !feof(file))
      {
        if (!g_running)
          break;
        LOGD(TAG, "Buffer underrun.");
        raspdif_fill_buffers(buffer_index, &block, depth, arguments.sample_rate, arguments.keep_alive);
        if (arguments.pcm_disable)
        {
          bcm283x_pcm_enable(false, false);
          LOGD(TAG, "PCM disabled.");
        }
        struct pollfd poll_list;
        poll_list.fd = fileno(file);
        poll_list.events = POLLIN;
        poll(&poll_list, 1, -1);
        if (arguments.pcm_disable && g_running)
        {
          bcm283x_pcm_enable(true, false);
          LOGD(TAG, "PCM enabled.");
        }
        continue;
      }

      int32_t sample_a = raspdif_parse_sample(arguments.format, &samples[0]);
      int32_t sample_b = raspdif_parse_sample(arguments.format, &samples[sample_size]);
      raspdif_buffer_t* buffer = &raspdif.control.virtual->buffers[buffer_index];
      if (raspdif_buffer_samples(buffer, &block, depth, sample_a, sample_b))
        buffer_index = (uint8_t)((buffer_index + 1) % RASPDIF_BUFFER_COUNT);
    }
  }

  raspdif_shutdown();
  return 0;
}
