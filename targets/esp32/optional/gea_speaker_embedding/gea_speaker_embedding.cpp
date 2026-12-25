// SPDX-License-Identifier: Apache-2.0
// Computes a speaker embedding with esp-dl. A task with a PSRAM stack maps the
// quantized .espdl model from a flash data partition, turns the clip into 80-bin
// mean-normalized log-fbank features and runs the model on them.
#include "gea_speaker_embedding.hpp"

#include <atomic>
#include <cmath>
#include <cstring>
#include <mutex>
#include <vector>

#include "dl_audio_common.hpp"
#include "dl_fft.hpp"
#include "dl_model_base.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "spi_flash_mmap.h"

namespace {

constexpr const char *TAG = "gea_speaker_emb";

constexpr int kSampleRate = 16000;
constexpr int kNumMelBins = 80;
constexpr int kWinLen = 400;   // 25 ms at 16 kHz
constexpr int kWinStep = 160;  // 10 ms at 16 kHz
constexpr int kFftSize = 512;
constexpr float kPreemphasis = 0.97f;
constexpr float kLowFreq = 20.0f;
constexpr float kHighFreq = 8000.0f;
constexpr float kLogEpsilon = 1.1920928955078125e-07f;

// At most this much of a clip is used, about 16 s.
constexpr size_t kMaxSnapshotBytes = 512 * 1024;

constexpr uint32_t kPsramCaps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
constexpr uint32_t kTaskStackBytes = 32 * 1024;
constexpr UBaseType_t kTaskPriority = 2;
constexpr BaseType_t kTaskCore = 1;

struct State {
  std::mutex mutex;

  // The task's copy of the clip, 16 kHz mono 16-bit, in PSRAM.
  int16_t *snapshot_pcm = nullptr;
  size_t snapshot_cap_bytes = 0;
  int snapshot_samples = 0;
  std::string requested_partition;

  // The loaded model, its flash mapping, and its buffers in PSRAM.
  std::string loaded_partition;
  const void *mmap_ptr = nullptr;
  esp_partition_mmap_handle_t mmap_handle = 0;
  bool mmap_active = false;
  dl::Model *model = nullptr;
  dl_fft_f32_t *fft_cfg = nullptr;
  float *win_func = nullptr;
  dl::audio::mel_filter_t *mel_filter = nullptr;
  float *fft_cache = nullptr;
  float *audio_buf = nullptr;
  float *feat_buf = nullptr;
  float *emb_cur = nullptr;
  int num_frames = 0;
  int target_samples = 0;
  int embedding_dim = 0;

  bool running = false;
  bool want_unload = false;
  bool has_result = false;
  bool pending_ok = false;
  std::vector<float> pending_embedding;
  std::string pending_error;
  double pending_load_ms = 0.0;
  double pending_pre_ms = 0.0;
  double pending_infer_ms = 0.0;

  // The run poll() reported last, which the getters return.
  std::vector<float> last_embedding;
  std::string last_error;
  double last_load_ms = 0.0;
  double last_pre_ms = 0.0;
  double last_infer_ms = 0.0;
};

State &state() {
  static State s;
  return s;
}

std::atomic<gea_speaker_embedding_internal_stack_fn_t> g_internal_stack_runner{nullptr};

bool call_on_internal_stack(void (*fn)(void *), void *arg) {
  const auto runner = g_internal_stack_runner.load(std::memory_order_acquire);
  if (!runner) return false;
  return runner(fn, arg);
}

struct MapPartitionArgs {
  const char *label = nullptr;
  const void *mapped_ptr = nullptr;
  esp_partition_mmap_handle_t handle = 0;
  size_t partition_size = 0;
  int free_pages = 0;
  esp_err_t err = ESP_ERR_NOT_FOUND;
};

void map_partition_cb(void *raw) {
  auto *args = static_cast<MapPartitionArgs *>(raw);
  const esp_partition_t *part =
      esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, args->label);
  if (!part) {
    args->err = ESP_ERR_NOT_FOUND;
    return;
  }
  args->partition_size = part->size;
  args->free_pages = spi_flash_mmap_get_free_pages(SPI_FLASH_MMAP_DATA);
  args->err = esp_partition_mmap(part, 0, part->size, ESP_PARTITION_MMAP_DATA, &args->mapped_ptr, &args->handle);
}

void unmap_partition_cb(void *raw) {
  auto *handle = static_cast<esp_partition_mmap_handle_t *>(raw);
  esp_partition_munmap(*handle);
}

struct DetachedResources {
  dl::Model *model = nullptr;
  esp_partition_mmap_handle_t mmap_handle = 0;
  bool mmap_active = false;
  dl_fft_f32_t *fft_cfg = nullptr;
  float *win_func = nullptr;
  dl::audio::mel_filter_t *mel_filter = nullptr;
  float *fft_cache = nullptr;
  float *audio_buf = nullptr;
  float *feat_buf = nullptr;
  float *emb_cur = nullptr;
  int16_t *snapshot_pcm = nullptr;

  bool any() const {
    return model != nullptr || mmap_active || fft_cfg != nullptr || win_func != nullptr || mel_filter != nullptr ||
           fft_cache != nullptr || audio_buf != nullptr || feat_buf != nullptr || emb_cur != nullptr ||
           snapshot_pcm != nullptr;
  }
};

void release_detached(const DetachedResources &r) {
  if (r.model) delete r.model;
  if (r.mmap_active) {
    esp_partition_mmap_handle_t handle = r.mmap_handle;
    if (!call_on_internal_stack(&unmap_partition_cb, &handle)) {
      ESP_LOGE(TAG, "partition munmap skipped: internal stack runner unavailable");
    }
  }
  if (r.fft_cfg) dl_rfft_f32_deinit(r.fft_cfg);
  if (r.win_func) heap_caps_free(r.win_func);
  if (r.mel_filter) dl::audio::mel_filter_deinit(r.mel_filter);
  if (r.fft_cache) heap_caps_free(r.fft_cache);
  if (r.audio_buf) heap_caps_free(r.audio_buf);
  if (r.feat_buf) heap_caps_free(r.feat_buf);
  if (r.emb_cur) heap_caps_free(r.emb_cur);
  if (r.snapshot_pcm) heap_caps_free(r.snapshot_pcm);
}

DetachedResources detach_model_resources(State &s) {
  DetachedResources r;
  r.model = s.model;
  r.mmap_handle = s.mmap_handle;
  r.mmap_active = s.mmap_active;
  r.fft_cfg = s.fft_cfg;
  r.win_func = s.win_func;
  r.mel_filter = s.mel_filter;
  r.fft_cache = s.fft_cache;
  r.audio_buf = s.audio_buf;
  r.feat_buf = s.feat_buf;
  r.emb_cur = s.emb_cur;

  s.loaded_partition.clear();
  s.model = nullptr;
  s.mmap_ptr = nullptr;
  s.mmap_handle = 0;
  s.mmap_active = false;
  s.fft_cfg = nullptr;
  s.win_func = nullptr;
  s.mel_filter = nullptr;
  s.fft_cache = nullptr;
  s.audio_buf = nullptr;
  s.feat_buf = nullptr;
  s.emb_cur = nullptr;
  s.num_frames = 0;
  s.target_samples = 0;
  s.embedding_dim = 0;
  return r;
}

void free_model_resources(State &s) {
  release_detached(detach_model_resources(s));
}

DetachedResources detach_all_locked(State &s) {
  DetachedResources r = detach_model_resources(s);
  r.snapshot_pcm = s.snapshot_pcm;
  s.snapshot_pcm = nullptr;
  s.snapshot_cap_bytes = 0;
  s.snapshot_samples = 0;
  s.want_unload = false;
  return r;
}

bool ensure_loaded(State &s, const std::string &partition, double &load_ms, std::string &err_out) {
  if (s.model != nullptr && s.loaded_partition == partition) {
    load_ms = 0.0;
    return true;
  }
  if (s.model != nullptr) {
    free_model_resources(s);
  }

  const int64_t t0 = esp_timer_get_time();

  // Mapping flash turns the cache off for a moment. A task whose stack is in
  // PSRAM can't do that, so it runs on an internal-RAM stack.
  MapPartitionArgs map_args;
  map_args.label = partition.c_str();
  if (!call_on_internal_stack(&map_partition_cb, &map_args)) {
    err_out = "internal_stack_unavailable";
    return false;
  }
  if (map_args.err != ESP_OK || map_args.mapped_ptr == nullptr) {
    ESP_LOGE(TAG,
             "mmap partition=%s failed err=0x%x size=%u free_mmap_kb=%d",
             partition.c_str(),
             static_cast<unsigned>(map_args.err),
             static_cast<unsigned>(map_args.partition_size),
             map_args.free_pages * 64);
    err_out = "partition_mmap_failed";
    return false;
  }
  s.mmap_ptr = map_args.mapped_ptr;
  s.mmap_handle = map_args.handle;
  s.mmap_active = true;

  // MODEL_LOCATION_IN_FLASH_RODATA takes the mapped pointer, so esp-dl doesn't
  // map the partition itself on this task's stack. The 0 keeps the tensors in
  // PSRAM, and `true` copies the weights there, where they are read faster.
  s.model = new dl::Model(static_cast<const char *>(s.mmap_ptr),
                          fbs::MODEL_LOCATION_IN_FLASH_RODATA,
                          0,
                          dl::MEMORY_MANAGER_GREEDY,
                          nullptr,
                          true);
  if (s.model == nullptr || !s.model->is_built()) {
    err_out = "model_load_failed";
    free_model_resources(s);
    return false;
  }
  s.model->minimize();

  auto inputs = s.model->get_inputs();
  auto outputs = s.model->get_outputs();
  if (inputs.empty() || outputs.empty()) {
    err_out = "model_io_empty";
    free_model_resources(s);
    return false;
  }

  dl::TensorBase *in_t = inputs.begin()->second;
  dl::TensorBase *out_t = outputs.begin()->second;
  s.num_frames = in_t->size / kNumMelBins;
  s.target_samples = (s.num_frames - 1) * kWinStep + kWinLen;
  s.embedding_dim = out_t->size;
  if (s.num_frames <= 0 || s.target_samples <= 0 || s.embedding_dim <= 0) {
    err_out = "model_bad_shape";
    free_model_resources(s);
    return false;
  }

  // The same features as dl::audio::Fbank, which would take its work buffer
  // from internal RAM.
  s.fft_cfg = dl_rfft_f32_init(kFftSize, kPsramCaps);
  s.win_func = dl::audio::win_func_init(dl::audio::WinType::HAMMING, kWinLen, kPsramCaps);
  s.mel_filter = dl::audio::mel_filter_init(
      kFftSize, kNumMelBins, static_cast<int>(kLowFreq), static_cast<int>(kHighFreq), kSampleRate, kPsramCaps);
  s.fft_cache = static_cast<float *>(heap_caps_aligned_alloc(16, sizeof(float) * kFftSize, kPsramCaps));
  s.audio_buf = static_cast<float *>(heap_caps_malloc(sizeof(float) * static_cast<size_t>(s.target_samples), kPsramCaps));
  s.feat_buf = static_cast<float *>(
      heap_caps_malloc(sizeof(float) * static_cast<size_t>(s.num_frames) * kNumMelBins, kPsramCaps));
  s.emb_cur = static_cast<float *>(heap_caps_malloc(sizeof(float) * static_cast<size_t>(s.embedding_dim), kPsramCaps));

  if (!s.fft_cfg || !s.win_func || !s.mel_filter || !s.fft_cache || !s.audio_buf || !s.feat_buf || !s.emb_cur) {
    err_out = "psram_alloc_failed";
    free_model_resources(s);
    return false;
  }

  s.loaded_partition = partition;
  load_ms = static_cast<double>(esp_timer_get_time() - t0) / 1000.0;
  ESP_LOGI(TAG,
           "loaded partition=%s frames=%d dim=%d in_dtype=%d out_dtype=%d load_ms=%.1f",
           partition.c_str(),
           s.num_frames,
           s.embedding_dim,
           static_cast<int>(in_t->dtype),
           static_cast<int>(out_t->dtype),
           load_ms);
  return true;
}

// dl::audio::mel_dotprod calls dl_base_dotprod, which esp-dl compiles only when
// the build includes its GRU or LSTM operator.
void mel_dotprod_f32(const float *x, const dl::audio::mel_filter_t *mel_filter, float *output) {
  const float *coeff = mel_filter->coeff;
  const int *bank_pos = mel_filter->bank_pos;
  const int nfilter = mel_filter->nfilter;
  int coeff_shift = 0;
  for (int j = 0; j < nfilter; j++) {
    const int x_shift = bank_pos[j * 2];
    const int len = bank_pos[j * 2 + 1] - x_shift + 1;
    float acc = 0.0f;
    for (int k = 0; k < len; k++) acc += coeff[coeff_shift + k] * x[x_shift + k];
    output[j] = acc;
    coeff_shift += len;
  }
}

void run_task(void *) {
  State &s = state();
  std::string partition;
  int src_len = 0;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    partition = s.requested_partition;
    src_len = s.snapshot_samples;
  }

  double load_ms = 0.0;
  double pre_ms = 0.0;
  double infer_ms = 0.0;
  std::string err;
  std::vector<float> embedding;
  bool ok = false;

  if (ensure_loaded(s, partition, load_ms, err)) {
    const int64_t t_pre0 = esp_timer_get_time();
    if (src_len < s.target_samples) {
      for (int i = 0; i < s.target_samples; i++) {
        s.audio_buf[i] = (i < src_len) ? (static_cast<float>(s.snapshot_pcm[i]) / 32768.0f) : 0.0f;
      }
    } else {
      const int start = (src_len - s.target_samples) / 2;
      for (int i = 0; i < s.target_samples; i++) {
        s.audio_buf[i] = static_cast<float>(s.snapshot_pcm[start + i]) / 32768.0f;
      }
    }

    for (int t = 0; t < s.num_frames; t++) {
      const float *frame_in = s.audio_buf + t * kWinStep;
      float *frame_out = s.feat_buf + t * kNumMelBins;
      std::memcpy(s.fft_cache, frame_in, sizeof(float) * kWinLen);
      dl::audio::remove_dc_offset(s.fft_cache, kWinLen);
      dl::audio::apply_preemphasis(s.fft_cache, kWinLen, kPreemphasis, s.fft_cache[0]);
      dl::audio::apply_window(s.fft_cache, kWinLen, s.win_func);
      std::memset(s.fft_cache + kWinLen, 0, sizeof(float) * (kFftSize - kWinLen));
      dl_rfft_f32_run(s.fft_cfg, s.fft_cache);
      dl::audio::compute_spectrum(s.fft_cache, kFftSize, true);
      mel_dotprod_f32(s.fft_cache, s.mel_filter, frame_out);
      for (int j = 0; j < kNumMelBins; j++) {
        frame_out[j] = logf(frame_out[j] > kLogEpsilon ? frame_out[j] : kLogEpsilon);
      }
    }

    for (int d = 0; d < kNumMelBins; d++) {
      float mean = 0.0f;
      for (int t = 0; t < s.num_frames; t++) mean += s.feat_buf[t * kNumMelBins + d];
      mean /= static_cast<float>(s.num_frames);
      for (int t = 0; t < s.num_frames; t++) s.feat_buf[t * kNumMelBins + d] -= mean;
    }

    dl::TensorBase *in_t = s.model->get_inputs().begin()->second;
    const int in_dim = in_t->size;
    if (in_t->dtype == dl::DATA_TYPE_INT8) {
      int8_t *dst = static_cast<int8_t *>(in_t->data);
      const float rescale = DL_RESCALE(in_t->exponent);
      for (int i = 0; i < in_dim; i++) dst[i] = dl::quantize<int8_t>(s.feat_buf[i], rescale);
    } else {
      int16_t *dst = static_cast<int16_t *>(in_t->data);
      const float rescale = DL_RESCALE(in_t->exponent);
      for (int i = 0; i < in_dim; i++) dst[i] = dl::quantize<int16_t>(s.feat_buf[i], rescale);
    }
    const int64_t t_infer0 = esp_timer_get_time();

    s.model->run();
    dl::TensorBase *out_t = s.model->get_outputs().begin()->second;
    const float out_scale = DL_SCALE(out_t->exponent);
    if (out_t->dtype == dl::DATA_TYPE_INT16) {
      const int16_t *src = static_cast<const int16_t *>(out_t->data);
      for (int i = 0; i < s.embedding_dim; i++) s.emb_cur[i] = dl::dequantize(src[i], out_scale);
    } else {
      const int8_t *src = static_cast<const int8_t *>(out_t->data);
      for (int i = 0; i < s.embedding_dim; i++) s.emb_cur[i] = dl::dequantize(src[i], out_scale);
    }
    const int64_t t_end = esp_timer_get_time();

    pre_ms = static_cast<double>(t_infer0 - t_pre0) / 1000.0;
    infer_ms = static_cast<double>(t_end - t_infer0) / 1000.0;
    embedding.assign(s.emb_cur, s.emb_cur + s.embedding_dim);
    ok = true;
  }

  bool do_unload = false;
  DetachedResources to_free;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (s.want_unload) {
      do_unload = true;
      to_free = detach_all_locked(s);
    } else {
      s.pending_ok = ok;
      s.pending_embedding = std::move(embedding);
      s.pending_error = std::move(err);
      s.pending_load_ms = load_ms;
      s.pending_pre_ms = pre_ms;
      s.pending_infer_ms = infer_ms;
      s.has_result = true;
      s.running = false;
    }
  }

  if (do_unload) {
    release_detached(to_free);
    std::lock_guard<std::mutex> lock(s.mutex);
    s.pending_ok = ok;
    s.pending_embedding = std::move(embedding);
    s.pending_error = std::move(err);
    s.pending_load_ms = load_ms;
    s.pending_pre_ms = pre_ms;
    s.pending_infer_ms = infer_ms;
    s.has_result = true;
    s.running = false;
  }

  vTaskDeleteWithCaps(nullptr);
}

}  // namespace

void gea_speaker_embedding_set_internal_stack_runner(gea_speaker_embedding_internal_stack_fn_t runner) {
  g_internal_stack_runner.store(runner, std::memory_order_release);
}

bool gea_speaker_embedding_running() {
  State &s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  return s.running;
}

bool gea_speaker_embedding_start(const char *partition_label, const uint8_t *pcm_bytes, size_t pcm_len) {
  if (!partition_label || partition_label[0] == '\0' || !pcm_bytes || pcm_len < 2) return false;

  const size_t copy_bytes = ((pcm_len > kMaxSnapshotBytes ? kMaxSnapshotBytes : pcm_len) / 2) * 2;
  if (copy_bytes < 2) return false;

  State &s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.running || s.has_result) return false;

  if (s.snapshot_cap_bytes < copy_bytes) {
    if (s.snapshot_pcm) {
      heap_caps_free(s.snapshot_pcm);
      s.snapshot_pcm = nullptr;
      s.snapshot_cap_bytes = 0;
    }
    s.snapshot_pcm = static_cast<int16_t *>(heap_caps_malloc(copy_bytes, kPsramCaps));
    if (!s.snapshot_pcm) {
      ESP_LOGE(TAG, "failed to allocate %u B PCM snapshot in PSRAM", static_cast<unsigned>(copy_bytes));
      return false;
    }
    s.snapshot_cap_bytes = copy_bytes;
  }

  std::memcpy(s.snapshot_pcm, pcm_bytes, copy_bytes);
  s.snapshot_samples = static_cast<int>(copy_bytes / sizeof(int16_t));
  s.requested_partition = partition_label;
  s.want_unload = false;
  s.running = true;

  const BaseType_t rc = xTaskCreatePinnedToCoreWithCaps(
      run_task, "gea_spk_emb", kTaskStackBytes, nullptr, kTaskPriority, nullptr, kTaskCore, kPsramCaps);
  if (rc != pdPASS) {
    s.running = false;
    ESP_LOGE(TAG, "speaker embedding task create failed");
    return false;
  }
  return true;
}

int gea_speaker_embedding_poll() {
  State &s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  if (!s.has_result) return 0;
  s.has_result = false;
  s.last_embedding = std::move(s.pending_embedding);
  s.pending_embedding.clear();
  s.last_error = std::move(s.pending_error);
  s.pending_error.clear();
  s.last_load_ms = s.pending_load_ms;
  s.last_pre_ms = s.pending_pre_ms;
  s.last_infer_ms = s.pending_infer_ms;
  return s.pending_ok ? 1 : -1;
}

int gea_speaker_embedding_length() {
  State &s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  return static_cast<int>(s.last_embedding.size());
}

float gea_speaker_embedding_at(int index) {
  State &s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  if (index < 0 || static_cast<size_t>(index) >= s.last_embedding.size()) return 0.0f;
  return s.last_embedding[static_cast<size_t>(index)];
}

std::string gea_speaker_embedding_last_error() {
  State &s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  return s.last_error;
}

double gea_speaker_embedding_last_load_ms() {
  State &s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  return s.last_load_ms;
}

double gea_speaker_embedding_last_preprocess_ms() {
  State &s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  return s.last_pre_ms;
}

double gea_speaker_embedding_last_infer_ms() {
  State &s = state();
  std::lock_guard<std::mutex> lock(s.mutex);
  return s.last_infer_ms;
}

void gea_speaker_embedding_unload() {
  State &s = state();
  DetachedResources to_free;
  {
    std::lock_guard<std::mutex> lock(s.mutex);
    if (s.running) {
      s.want_unload = true;
      return;
    }
    to_free = detach_all_locked(s);
  }
  release_detached(to_free);
}

// Named in CMakeLists.txt, which explains it.
extern "C" void gea_speaker_embedding_link_anchor() {}

// Replaces esp-dl's module_forward_dual_core(), which keeps 4.5 KB of internal
// RAM for two worker tasks even though this file runs the model on one core. With
// this version, which runs the two halves in turn, the linker drops them.
extern "C" void __wrap__ZN2dl6module24module_forward_dual_coreEPNS0_6ModuleEPvS3_(
    dl::module::Module *op, void *args1, void *args2) {
  op->forward_args(args1);
  op->forward_args(args2);
}
