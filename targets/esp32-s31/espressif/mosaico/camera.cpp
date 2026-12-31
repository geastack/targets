// SPDX-License-Identifier: Apache-2.0
#include "camera.h"
#include "display.h"
#include "image.h"
#include "host/backends.h"
#include "host/camera_frame.h"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <vector>

#if GEA_MOSAICO_CAMERA_ENABLED
#include "driver/jpeg_encode.h"
#include "chip_bindings/displays/ppa_scaled_blit.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "esp_heap_caps.h"
#include "freertos/task.h"
#include "mosaico_module_camera.h"
#include "bsp/subboard.h"
#include "driver/i2c_master.h"

namespace gea::platform::camera {
namespace {
namespace pixel = gea::framework::graphics::pixel;
namespace frame = gea::host::camera_frame;
constexpr char kTag[] = "mosaico_camera";
constexpr std::int64_t kFrameIntervalUs = 2'000'000;
// The sensor supplies the cadence. Publish immutable frames so display DMA
// and software scaling never hold the capture worker's publication lock.
struct Preview {
  std::vector<pixel::native_t> pixels;
  int width, height;
  bool copied = false;
};

void logCameraMemory(const char *stage) {
  constexpr auto caps = MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_DEFAULT;
  ESP_LOGI(kTag, "%s: internal DMA free=%u largest=%u, PSRAM free=%u", stage,
           unsigned(heap_caps_get_free_size(caps)), unsigned(heap_caps_get_largest_free_block(caps)),
           unsigned(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
}

class CameraDriver final : public CameraFrameProvider {
public:
  mosaico_camera_handle_t camera = nullptr;
  jpeg_encoder_handle_t encoder = nullptr;
  std::uint8_t *rgb = nullptr;
  std::uint8_t *jpeg = nullptr;
  std::size_t rgbCapacity = 0, jpegCapacity = 0;
  frame::Size size;
  frame::Size previewSize, sensor;
  ppa_client_handle_t converter = nullptr;
  std::mutex photoLock;
  pixel::native_t *photo = nullptr;
  SemaphoreHandle_t ready = nullptr;
  bool single = false;
  std::atomic<unsigned> previewCopies{0};
  std::atomic<bool> previewRequested{true};
  std::atomic<bool> running{false};
  std::atomic<bool> mirror{false};
  SemaphoreHandle_t exited = nullptr;
  std::mutex operations;
  std::mutex lock;
  std::string latest;
  std::int64_t publishedAt = 0;
  std::shared_ptr<Preview> current;
  std::atomic<unsigned> freshCopies{0}, ppaCopies{0};

  std::atomic<int> zoomPercent{100}, brightness{0};
  std::mutex clipLock;
  std::FILE *clip = nullptr;
  std::string clipPath;
  std::int64_t started = 0, nextFrame = 0, period = 0;
  unsigned written = 0;
  std::int64_t encodeTime = 0, writeTime = 0;
  // The decoder needs a contiguous native-size plane while browsing. Only
  // reserve the encoder's plane and write queue between shutter and stop.
  std::uint8_t *plane = nullptr, *chunk = nullptr;
  StreamBufferHandle_t queue = nullptr;
  SemaphoreHandle_t drained = nullptr;
  std::atomic<bool> finishing{false}, failed{false};
  static constexpr unsigned chunkBytes = 32768, queueBytes = 512 * 1024;
  int quality = 28;
  unsigned peak = 0, total = 0;

  static void writer(void *opaque) {
    auto &s = *static_cast<CameraDriver *>(opaque);
    while (!s.failed.load()) {
      if (s.finishing.load() && !xStreamBufferBytesAvailable(s.queue)) break;
      const auto n = xStreamBufferReceive(s.queue, s.chunk, chunkBytes, pdMS_TO_TICKS(20));
      if (!n) continue;
      const auto before = esp_timer_get_time();
      if (std::fwrite(s.chunk, 1, n, s.clip) != n) s.failed.store(true);
      s.writeTime += esp_timer_get_time() - before;
    }
    xSemaphoreGive(s.drained);
    vTaskDeleteWithCaps(nullptr);
  }

  void releaseSink() {
    if (queue) vStreamBufferDeleteWithCaps(queue);
    if (drained) vSemaphoreDelete(drained);
    queue = nullptr;
    drained = nullptr;
    std::free(chunk);
    std::free(plane);
    chunk = plane = nullptr;
  }

  bool startClip(const std::string &path, double fps) {
    std::lock_guard guard(clipLock);
    if (!running.load() || clip || path.empty() || !std::isfinite(fps)) return false;
    clip = std::fopen(path.c_str(), "wbx");
    if (!clip) return false;
    clipPath = path;
    single = path.size() >= 4 && path.compare(path.size() - 4, 4, ".jpg") == 0;
    plane = static_cast<std::uint8_t *>(heap_caps_aligned_alloc(128, sensor.width * sensor.height * 2,
                                                              MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    encodeTime = writeTime = peak = total = 0;
    quality = 28;
    finishing.store(false);
    failed.store(false);
    if (!single && plane) {
      std::setvbuf(clip, nullptr, _IONBF, 0);
      chunk = static_cast<std::uint8_t *>(std::malloc(chunkBytes));
      queue = xStreamBufferCreateWithCaps(queueBytes, chunkBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
      drained = xSemaphoreCreateBinary();
    }
    if (!plane || (!single && (!chunk || !queue || !drained ||
        xTaskCreatePinnedToCoreWithCaps(writer, "camera_nand", 6144, this, 3, nullptr, 0,
                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS))) {
      releaseSink();
      std::fclose(clip);
      clip = nullptr;
      std::remove(path.c_str());
      return false;
    }
    started = esp_timer_get_time();
    nextFrame = started;
    period = std::int64_t(1'000'000 / (fps > 0 ? std::clamp(fps, 1.0, 15.0) : 15.0));
    written = 0;
    ESP_LOGI(kTag, "Recording %s", path.c_str());
    return true;
  }

  double stopClip() {
    std::unique_lock guard(clipLock);
    // A single-frame sink can be closed immediately after opening it.
    // Wait only for this shutter request and never delay camera shutdown.
    const auto request = started;
    while (running.load() && !failed.load() && clip && single && !written && started == request &&
           esp_timer_get_time() - started < 1'000'000) {
      guard.unlock();
      vTaskDelay(1);
      guard.lock();
    }
    if (!clip || started != request) return -1;
    const auto duration = esp_timer_get_time() - started;
    if (queue) {
      finishing.store(true);
      xSemaphoreTake(drained, portMAX_DELAY);
    }
    const bool saved = std::fclose(clip) == 0 && written && !failed.load();
    clip = nullptr;
    releaseSink();
    if (!written) std::remove(clipPath.c_str());
    ESP_LOGI(kTag, "Recording stopped: %u frames in %lld ms, saved=%d",
             written, static_cast<long long>(duration / 1000), int(saved));
    if (written) ESP_LOGI(kTag, "Average encode %u us, write %u us",
                          unsigned(encodeTime / written), unsigned(writeTime / written));
    ESP_LOGI(kTag, "Clip %u bytes, peak queue %u, quality %d", total, peak, quality);
    return saved ? duration / 1000.0 : -1;
  }

  // The DVP frame is borrowed only until return_frame. Use a dedicated SRM
  // client on this worker, separate from the UI's canvas client.
  bool convert(const mosaico_camera_frame_t &src, int left, int top, int cw, int ch,
               int w, int h, int bias, std::uint8_t *output, bool yuv = false) {
    const auto bytes = std::size_t(w) * h * 2;
    if (!output || (bytes & 127)) return false;
    ppa_srm_oper_config_t op{};
    op.in.buffer = src.data;
    op.in.pic_w = src.bytes_per_line ? src.bytes_per_line / 2 : src.width;
    op.in.pic_h = src.height;
    op.in.block_offset_x = left;
    op.in.block_offset_y = top;
    op.in.block_w = cw;
    op.in.block_h = ch;
    op.in.srm_cm = PPA_SRM_COLOR_MODE_YUV422_UYVY;
    op.in.yuv_range = PPA_COLOR_RANGE_LIMIT;
    op.in.yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601;
    op.out.buffer = output;
    op.out.buffer_size = bytes;
    op.out.pic_w = w;
    op.out.pic_h = h;
    op.out.srm_cm = yuv ? PPA_SRM_COLOR_MODE_YUV420 : PPA_SRM_COLOR_MODE_RGB565;
    op.out.yuv_range = PPA_COLOR_RANGE_FULL;
    op.out.yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601;
    op.rotation_angle = PPA_SRM_ROTATION_ANGLE_180;
    op.scale_x = float(w) / cw;
    op.scale_y = float(h) / ch;
    op.mode = PPA_TRANS_MODE_BLOCKING;
    // IDF synchronizes the input and invalidates the output for SRM.
    // The aligned YUV plane goes straight from PPA to JPEG via DMA.
    if (ppa_do_scale_rotate_mirror(converter, &op) != ESP_OK) return false;
    if (yuv) return true;
    if (esp_cache_msync(output, bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C) != ESP_OK) return false;
    // SRM truncates scales to sixteenths. Extend the final column and
    // row for non-divisible crops (424 * 3 = 1272), never reuse stale data.
    const int cols = (int(op.scale_x * 16) * cw) / 16;
    const int rows = (int(op.scale_y * 16) * ch) / 16;
    auto *pixels = reinterpret_cast<std::uint16_t *>(output);
    if (cols < w) for (int y = 0; y < rows; ++y)
      std::fill(pixels + y*w + cols, pixels + (y+1)*w, pixels[y*w + cols - 1]);
    for (int y = rows; y < h; ++y)
      std::copy_n(pixels + (rows-1)*w, w, pixels + y*w);
    if (bias) {
      for (int i = 0; i < w * h; ++i) {
        const auto v = pixels[i];
        pixels[i] = (std::clamp((v >> 11) + bias / 8, 0, 31) << 11) |
                    (std::clamp(((v >> 5) & 63) + bias / 4, 0, 63) << 5) |
                    std::clamp((v & 31) + bias / 8, 0, 31);
      }
    }
    return true;
  }

  // APP15 gives the player a bounded random read per JPEG and the actual
  // capture time, including frames skipped during slow NAND writes.
  bool writeJpeg(std::uint32_t count, std::uint32_t elapsed) {
    if (single) return std::fwrite(jpeg, 1, count, clip) == count;
    std::uint8_t header[] = {0xff,0xd8,0xff,0xef,0,14,'G','E','A','1',0,0,0,0,0,0,0,0};
    for (int i = 0; i < 4; ++i) {
      header[10+i] = (count + 16) >> (8*i);
      header[14+i] = elapsed >> (8*i);
    }
    if (count + 16 > xStreamBufferSpacesAvailable(queue)) return false;
    return xStreamBufferSend(queue, header, sizeof(header), 0) == sizeof(header) &&
           xStreamBufferSend(queue, jpeg + 2, count - 2, 0) == count - 2;
  }

  bool directYuv = false;
  bool prepareFrame(const mosaico_camera_frame_t &source, int left, int top, int cw, int ch,
                 int bias, std::int64_t now) {
    std::unique_lock still(photoLock);
    std::unique_lock guard(clipLock);
    const bool due = clip && !failed.load() && now >= started && now + period / 2 >= nextFrame && (!single || !written);
    if (!due && !photo) return false;
    auto *dest = due ? plane : reinterpret_cast<std::uint8_t *>(photo);
    directYuv = due && !single && !photo && !bias && cw == sensor.width && ch == sensor.height;
    if (!convert(source, left, top, cw, ch, sensor.width, sensor.height, bias, dest, directYuv)) return false;
    const auto bytes = sensor.width * sensor.height * 2;
    if (photo) {
      if (due) std::memcpy(photo, plane, bytes);
      pixel::rgb565ToPanelOrder(photo, sensor.width * sensor.height);
      photo = nullptr;
      xSemaphoreGive(ready);
    }
    return due;
  }

  void saveFrame(std::int64_t now) {
    std::lock_guard guard(clipLock);
    if (!clip || now < started || now + period / 2 < nextFrame) return;
    const auto bytes = sensor.width * sensor.height * 2;
    // Anchor deadlines to the first actual sensor frame. A delayed frame
    // must not discard the next period when the sensor can catch up.
    if (!written || now - nextFrame >= period * 2) nextFrame = now;
    nextFrame += period;
    jpeg_encode_cfg_t config{};
    config.width = sensor.width;
    config.height = sensor.height;
    config.src_type = directYuv ? JPEG_ENCODE_IN_FORMAT_YUV420 : JPEG_ENCODE_IN_FORMAT_RGB565;
    config.sub_sample = single ? JPEG_DOWN_SAMPLING_YUV422 : JPEG_DOWN_SAMPLING_YUV420;
    config.image_quality = single ? 92 : quality;
    const auto begin = esp_timer_get_time();
    std::uint32_t count = 0;
    const auto result = jpeg_encoder_process(encoder, &config, plane, directYuv ? bytes * 3 / 4 : bytes, jpeg, jpegCapacity, &count);
    const auto compressed = esp_timer_get_time();
    encodeTime += compressed - begin;
    if (result != ESP_OK || count < 4 || !writeJpeg(count, (now - started) / 1000)) {
      ESP_LOGE(kTag, "Recording failed: encoder=%s, bytes=%u", esp_err_to_name(result), unsigned(count));
      failed.store(true);
      return;
    }
    total += count;
    if (queue) {
      // Control compressed bytes per frame instead of discarding frames or
      // scaling the image. Back off promptly when NAND starts falling behind.
      const unsigned pending = xStreamBufferBytesAvailable(queue);
      peak = std::max(peak, pending);
      if (pending > queueBytes / 3 || count > 42000) quality = std::max(8, quality - 4);
      else if (pending < 65000 && count < 32000) quality = std::min(80, quality + 2);
      if (written % 30 == 0) ESP_LOGI(kTag, "Video frame %u: prepare %u us, encode %u us, %u bytes, queued %u, q=%d",
          written + 1, unsigned(begin - now), unsigned(compressed - begin), unsigned(count), pending, quality);
    }
    ++written;
  }

  std::string takeFrameDataUrl() override {
    std::unique_lock guard(lock, std::try_to_lock);
    if (!guard.owns_lock()) return {};
    std::string result;
    result.swap(latest);
    if (esp_timer_get_time() - publishedAt > kFrameIntervalUs) return {};
    return result;
  }

  static void captureTask(void *opaque) {
    auto &self = *static_cast<CameraDriver *>(opaque);
    std::int64_t nextEncode = 0;
    std::shared_ptr<Preview> next;
    unsigned received = 0, rejected = 0;
    std::int64_t previewReportAt = esp_timer_get_time();
    unsigned previewFrames = 0;
    unsigned consecutiveTimeouts = 0;
    while (self.running.load()) {
      mosaico_camera_frame_t source{};
      const auto got = mosaico_camera_get_frame(self.camera, &source);
      if (got != ESP_OK) {
        ++rejected;
        if (got == ESP_ERR_TIMEOUT && ++consecutiveTimeouts == 3 && self.running.load()) {
          // No frame is borrowed here. Re-arm a stalled DVP queue through the
          // SDK's stream lifecycle instead of leaving the viewer frozen forever.
          const auto restarted = mosaico_camera_restart(self.camera);
          ESP_LOGW(kTag, "Camera timeout recovery: %s", esp_err_to_name(restarted));
          consecutiveTimeouts = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        continue;
      }
      consecutiveTimeouts = 0;
      const auto now = esp_timer_get_time();
      bool converted = false;
      ++received;
      const std::size_t stride = source.bytes_per_line ? source.bytes_per_line : source.width * 2;
      const bool valid = source.pixel_format == V4L2_PIX_FMT_UYVY && stride && source.size / stride >= source.height;
      const int zoom = self.zoomPercent.load();
      const int bias = self.brightness.load();
      const int cw = (int(source.width) * 100 / zoom) & ~3;
      const int ch = int(source.height) * 100 / zoom;
      const int left = ((int(source.width) - cw) / 2) & ~1;
      const int top = (int(source.height) - ch) / 2;
      // A hidden camera only drains DVP. Keep its sensor lease stable while
      // the gallery uses the hardware decoder and PSRAM bandwidth.
      const bool render = valid && self.previewRequested.exchange(false);
      if (render) {
        if (!next || next.use_count() != 1) next = std::make_shared<Preview>();
        next->copied = false;
        const int w = next->width = self.previewSize.width;
        const int h = next->height = self.previewSize.height;
        auto &preview = next->pixels;
        preview.resize(std::size_t(w) * h);
        if (self.convert(source, left, top, cw, ch, w, h, bias, self.rgb)) {
          std::memcpy(preview.data(), self.rgb, preview.size() * 2);
          pixel::rgb565ToPanelOrder(preview.data(), w * h);
        } else {
          const auto channel = [](int value) { return std::uint8_t(std::clamp(value, 0, 255)); };
          for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
            // The left-slot sensor is mounted upside down. Subsample directly
            // from the sensor buffer, correcting its mounting without a resize pass.
            const int sx = left + cw - 1 - x * cw / w;
            const int sy = top + ch - 1 - y * ch / h;
            const auto *pair = static_cast<const std::uint8_t *>(source.data) +
                std::size_t(sy) * stride + std::size_t(sx / 2) * 4;
            const int c = std::max(0, int(pair[sx & 1 ? 3 : 1]) - 16 + bias);
            const int u = int(pair[0]) - 128, v = int(pair[2]) - 128;
            preview[y * w + x] = pixel::nativeColor(
                channel((298 * c + 409 * v + 128) >> 8),
                channel((298 * c - 100 * u - 208 * v + 128) >> 8),
                channel((298 * c + 516 * u + 128) >> 8));
          }
        }
      }
      if (valid && now >= nextEncode) {
        // There is only one upload slot. Avoid repeatedly encoding a JPEG
        // nobody consumes, including during local recording and playback.
        std::lock_guard guard(self.lock);
        if (!self.latest.empty()) nextEncode = now + 65000;
      }
      if (valid && now >= nextEncode) {
        nextEncode = now + kFrameIntervalUs;
        converted = frame::uyvyToRgb888Ccw90(
            static_cast<const std::uint8_t *>(source.data) + top * stride + left * 2,
            source.size - top * stride - left * 2, cw, ch, stride, self.rgb, self.rgbCapacity,
            self.size.width, self.size.height, self.mirror.load());
      }
      if (converted) self.publishJpeg(bias);
      const bool save = valid && self.prepareFrame(source, left, top, cw, ch, bias, now);
      const auto returned = mosaico_camera_return_frame(self.camera, &source);
      if (returned != ESP_OK) {
        ESP_LOGE(kTag, "Return camera buffer failed: %s", esp_err_to_name(returned));
        self.running.store(false);
        break;
      }
      if (render) {
        std::lock_guard guard(self.lock);
        self.current.swap(next);
        ++previewFrames;
      }
      if (save) {
        self.saveFrame(now);
        vTaskDelay(1);
      }
      if (now - previewReportAt >= 5'000'000) {
        ESP_LOGI(kTag, "Preview: %u received, %u rejected, %u sampled, %u distinct, %u copies, %u PPA in %lld ms",
                 received, rejected, previewFrames, self.freshCopies.exchange(0),
                 self.previewCopies.exchange(0), self.ppaCopies.exchange(0),
                 static_cast<long long>((now - previewReportAt) / 1000));
        received = rejected = previewFrames = 0;
        previewReportAt = now;
      }
      if (!self.running.load()) break;

    }
    xSemaphoreGive(self.exited);
    vTaskDeleteWithCaps(nullptr);
  }

  void publishJpeg(int bias) {
    for (std::size_t i = 0; i < std::size_t(size.width) * size.height; ++i) {
      auto *color = rgb + i * 3;
      // ESP-IDF's RGB888 encoder input is explicitly BGR24 (jpeg_types.h).
      if (bias) for (int j = 0; j < 3; ++j)
        color[j] = std::uint8_t(std::clamp(int(color[j]) + (298 * bias / 256), 0, 255));
      std::swap(color[0], color[2]);
    }
    jpeg_encode_cfg_t config{};
    config.width = size.width;
    config.height = size.height;
    config.src_type = JPEG_ENCODE_IN_FORMAT_RGB888;
    config.sub_sample = JPEG_DOWN_SAMPLING_YUV420;
    config.image_quality = 70;
    std::uint32_t jpegSize = 0;
    const auto encoded = jpeg_encoder_process(encoder, &config, rgb,
        size.width * size.height * 3, jpeg, jpegCapacity, &jpegSize);
    if (encoded != ESP_OK) {
      ESP_LOGW(kTag, "JPEG encode failed: %s", esp_err_to_name(encoded));
      return;
    }
    auto url = frame::jpegDataUrl(jpeg, jpegSize);
    if (url.empty()) return;
    std::lock_guard guard(lock);
    latest.swap(url);
    publishedAt = esp_timer_get_time();
  }

  void closeResources() {
    Camera::setFrameProvider(nullptr);
    running.store(false);
    stopClip();
    zoomPercent.store(100);
    brightness.store(0);
    if (exited) {
      // Sensor reads have a 1000ms deadline and JPEG has a 500ms deadline.
      // If a driver nevertheless stalls, preserve its live buffers/handles
      // and let a later close/open retry cleanup instead of hanging the app.
      if (xSemaphoreTake(exited, pdMS_TO_TICKS(2000)) != pdTRUE) {
        ESP_LOGE(kTag, "Camera worker did not stop within 2000ms; resources retained");
        return;
      }
      vSemaphoreDelete(exited);
      exited = nullptr;
    }
    if (camera) {
      const auto result = mosaico_camera_del(camera);
      if (result == ESP_OK) {
        camera = nullptr;
      } else {
        // The SDK retains its context when teardown fails; never erase the
        // sole handle to that still-owned device or its outstanding buffers.
        ESP_LOGE(kTag, "Camera cleanup failed: %s", esp_err_to_name(result));
      }
    }
    if (!camera) mosaico_module_mgr_deinit();
    if (converter) { ppa_unregister_client(converter); converter = nullptr; }
    if (encoder) { jpeg_del_encoder_engine(encoder); encoder = nullptr; }
    std::free(rgb); rgb = nullptr; rgbCapacity = 0;
    std::free(jpeg); jpeg = nullptr; jpegCapacity = 0;
    std::lock_guard guard(lock);
    std::string().swap(latest);
    current.reset();
    freshCopies.store(0);
    ppaCopies.store(0);
    size = {};
    previewSize = {};
    sensor = {};
    previewCopies.store(0);
    previewRequested.store(true);
  }

  void close() {
    std::lock_guard operation(operations);
    closeResources();
  }

  bool open() {
    std::lock_guard operation(operations);
    if (running.load()) return true;
    closeResources();
    if (camera) return false;
    logCameraMemory("Before sensor");
    mosaico_camera_config_t config = MOSAICO_CAMERA_DEFAULT_CONFIG();
    // The two sensors have different supported sizes. Let the SDK detect
    // either sensor's UYVY default, then downsample for upload on this worker.
    // Keep the SDK's 1000ms deadline: stream startup dequeues the first
    // frame too, and the SC101IOT does not reliably deliver it within 100ms.
    // The module bus (SCCB plus the module EEPROM, internal pull-ups only)
    // occasionally hangs mid-way through the sensor's register table: the
    // sensor is detected, then a write times out with the bus still busy.
    // Opening tears everything down on failure, so clock the bus free and try
    // again before reporting the camera unavailable.
    constexpr int kOpenAttempts = 3;
    esp_err_t result = ESP_FAIL;
    for (int attempt = 1; attempt <= kOpenAttempts; ++attempt) {
      result = mosaico_camera_new(&config, &camera);
      if (result == ESP_OK) result = mosaico_camera_open(camera);
      if (result == ESP_OK || result == ESP_ERR_NO_MEM || result == ESP_ERR_NOT_SUPPORTED ||
          result == ESP_ERR_INVALID_STATE || result == ESP_ERR_NOT_FOUND || attempt == kOpenAttempts) break;
      ESP_LOGW(kTag, "Camera open attempt %d failed (%s); resetting the module I2C bus", attempt, esp_err_to_name(result));
      closeResources();
      if (camera) break;
      if (i2c_master_bus_handle_t bus = bsp_subboard_get_i2c_bus()) i2c_master_bus_reset(bus);
      vTaskDelay(pdMS_TO_TICKS(50));
    }
    mosaico_camera_info_t info{};
    if (result == ESP_OK) result = mosaico_camera_get_info(camera, &info);
    if (result == ESP_OK) {
      std::lock_guard guard(lock);
      size = frame::uploadSize(info.width, info.height);
      sensor = {int(info.width), int(info.height)};
      previewSize = {320, int(320 * info.height / info.width)};
      if (info.pixel_format != V4L2_PIX_FMT_UYVY || size.width == 0) result = ESP_ERR_NOT_SUPPORTED;
    }
    if (result == ESP_OK) {
      jpeg_encode_memory_alloc_cfg_t memory{};
      rgbCapacity = std::max(previewSize.width * previewSize.height * 2, size.width * size.height * 3);
      rgb = static_cast<std::uint8_t *>(heap_caps_aligned_alloc(128, rgbCapacity, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
      memory.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER;
      jpeg = static_cast<std::uint8_t *>(jpeg_alloc_encoder_mem(768 * 1024, &memory, &jpegCapacity));
      if (!rgb || !jpeg) result = ESP_ERR_NO_MEM;
    }
    if (result == ESP_OK) {
      jpeg_encode_engine_cfg_t engine{};
      engine.timeout_ms = 500;
      logCameraMemory("Before JPEG");
      result = jpeg_new_encoder_engine(&engine, &encoder);
    }
    if (result == ESP_OK) {
      ppa_client_config_t cfg{};
      cfg.oper_type = PPA_OPERATION_SRM;
      cfg.max_pending_trans_num = 1;
      result = ppa_register_client(&cfg, &converter);
    }
    if (result == ESP_OK) result = mosaico_camera_start_stream(camera);
    if (result != ESP_OK) {
      ESP_LOGE(kTag, "Left-slot camera open failed: %s", esp_err_to_name(result));
      closeResources();
      return false;
    }
    exited = xSemaphoreCreateBinary();
    if (!exited) { closeResources(); return false; }
    running.store(true);
    TaskHandle_t worker = nullptr;
    // Camera media writes target the external NAND volume. The stack
    // lives in PSRAM: the internal DMA heap is what the camera's own DVP
    // descriptors and the codec's I2S rings must share.
    if (xTaskCreatePinnedToCoreWithCaps(captureTask, "gea_camera", 6144, this, 6, &worker, 1,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
      // No worker exists to signal the completion semaphore.
      vSemaphoreDelete(exited); exited = nullptr;
      closeResources();
      return false;
    }
    Camera::setFrameProvider(this);
    logCameraMemory("Streaming");
    gea::framework::camera::registerCameraSurface();
    ESP_LOGI(kTag, "DVP camera streaming: %ux%u -> upright %dx%d JPEG, one frame per 2s",
             unsigned(info.width), unsigned(info.height), size.width, size.height);
    return true;
  }
};

CameraDriver &driver() { static CameraDriver state; return state; }
} // namespace

bool Camera::isAvailable() { return true; }
bool Camera::hasPermission() { return true; }
bool Camera::requestPermission() { return true; }
bool Camera::open(const std::string &hint, int, int) {
  if (hint != "back" && hint != "front" && hint != "external" && hint != "mosaico-left-dvp") return false;
  return driver().open();
}
void Camera::close() { driver().close(); }
extern "C" void gea_platform_camera_release_program() {
  if (Camera::isOpen()) Camera::close();
}
bool Camera::isOpen() { return driver().running.load(); }
int Camera::width() { auto &state = driver(); std::lock_guard guard(state.lock); return state.sensor.width; }
int Camera::height() { auto &state = driver(); std::lock_guard guard(state.lock); return state.sensor.height; }
int Camera::orientation() { return 180; }
Facing Camera::currentFacing() { return Facing::External; }
std::string Camera::currentFacingString() { return "external"; }
int Camera::deviceCount() { return 1; }
DeviceInfo Camera::deviceAt(int index) {
  return index == 0 ? DeviceInfo{"mosaico-left-dvp", Facing::External, width(), height()} : DeviceInfo{};
}

// Keep the DMA base aligned and place the image with a block offset. Row
// 105 of a square 480 px canvas starts halfway through a cache line.
static bool scaleWithPpa(const Preview &src, pixel::native_t *dst, int w, int h, int fit, bool mirror) {
  namespace ppa = gea::platform::display::ppa;
  const int sw = src.width, sh = src.height;
  if (fit != 1 || (16 * w) % sw || w < sw || w / sw >= PPA_LL_SRM_SCALING_INT_MAX) return false;
  const float scale = float(w) / sw;
  const int rows = sh * w / sw;
  if (rows > h || (h - rows) % 2) return false;
  const int pad = (h - rows) / 2;
  const std::size_t border = std::size_t(pad) * w;
  auto *out = dst + border;
  const std::size_t bytes = std::size_t(h) * w * sizeof(*dst);
  if ((reinterpret_cast<std::uintptr_t>(dst) | bytes) & 127) return false;
  auto client = ppa::detail::client(PPA_OPERATION_SRM);
  if (!client) return false;
  ppa::detail::writeBackSource(src.pixels.data(), sw, sh);
  if (esp_cache_msync(dst, bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M) != ESP_OK) return false;
  ppa_srm_oper_config_t op{};
  op.in.buffer = src.pixels.data();
  op.in.pic_w = op.in.block_w = sw;
  op.in.pic_h = op.in.block_h = sh;
  op.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
  op.out.buffer = dst;
  op.out.buffer_size = bytes;
  op.out.pic_w = w;
  op.out.pic_h = h;
  op.out.block_offset_y = pad;
  op.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
  op.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
  op.scale_x = op.scale_y = static_cast<float>(scale);
  op.mirror_x = mirror;
  // SRM interpolates RGB channels. Decode panel-order input before filtering,
  // then convert its standard RGB565 output back to the canvas format.
  op.byte_swap = GEA_EMBEDDED_PIXEL_PANEL_ENDIAN;
  op.mode = PPA_TRANS_MODE_BLOCKING;
  const auto status = ppa_do_scale_rotate_mirror(client, &op);
  if (esp_cache_msync(dst, bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C) != ESP_OK || status != ESP_OK) return false;
  pixel::rgb565ToPanelOrder(out, rows * w);
  std::fill_n(dst, border, pixel::native_t{});
  std::fill_n(out + std::size_t(rows) * w, border, pixel::native_t{});
  return true;
}

// Centered nearest-neighbour mapping for fractional scales, crops and stills.
// Evaluate the inverse transform once per column and row, with exact integer edges.
static void scaleOnCpu(const Preview &src, pixel::native_t *dst, int w, int h, int fit, bool mirror) {
  const int sw = src.width, sh = src.height;
  const bool byWidth = fit == 1 ? w * sh <= h * sw : w * sh >= h * sw;
  const int num = byWidth ? w : h, den = byWidth ? sw : sh;
  const auto map = [=](int pos, int dest, int source) {
    if (fit == 2) return pos * source / dest;
    const int v = (2 * pos - dest) * den + source * num;
    return v < 0 || v >= 2 * source * num ? -1 : v / (2 * num);
  };
  std::vector<int> columns(w);
  for (int x = 0; x < w; ++x) {
    const int sx = map(x, w, sw);
    columns[x] = mirror && sx >= 0 ? sw - 1 - sx : sx;
  }
  for (int y = 0; y < h; ++y) {
    const int sy = map(y, h, sh);
    auto *out = dst + std::size_t(y) * w;
    if (sy < 0) { std::fill_n(out, w, pixel::native_t{}); continue; }
    const auto *row = src.pixels.data() + sy * sw;
    for (int x = 0; x < w; ++x) out[x] = columns[x] < 0 ? pixel::native_t{} : row[columns[x]];
  }
}

bool Camera::fillPreview(pixel::native_t *dst, int w, int h, int fit, bool mirror) {
  if (!dst || w <= 0 || h <= 0) return false;
  auto &state = driver();
  state.previewRequested.store(true);
  std::shared_ptr<Preview> src;
  {
    std::lock_guard guard(state.lock);
    src = state.current;
    if (!src) return false;
    if (!src->copied) { src->copied = true; ++state.freshCopies; }
  }
  if (scaleWithPpa(*src, dst, w, h, fit, mirror)) ++state.ppaCopies;
  else scaleOnCpu(*src, dst, w, h, fit, mirror);
  ++state.previewCopies;
  return true;
}
void Camera::drawPreview(int x, int y, int w, int h) {
  if (w <= 0) w = width();
  if (h <= 0) h = height();
  if (w <= 0 || h <= 0) return;
  std::vector<pixel::native_t> buffer(std::size_t(w) * h);
  if (!fillPreview(buffer.data(), w, h, 2, false)) return;
  struct Raster { const pixel::native_t *pixels; int width; int x; int y; } raster{buffer.data(), w, x, y};
  gea::platform::display::Display::streamRect(x, y, w, h,
      [](pixel::native_t *dst, int columns, int rows, int column, int row, void *context) {
        auto &image = *static_cast<Raster *>(context);
        for (int i = 0; i < rows; ++i) std::memcpy(dst + i * columns,
            image.pixels + (row - image.y + i) * image.width + column - image.x,
            columns * sizeof(pixel::native_t));
      }, &raster);
}
int Camera::previewMode() { return 0; }
void Camera::positionPreviewLayer(int, int, int, int) {}
void Camera::hidePreviewLayer() {}
void Camera::presentNativeOverlay() {}
int Camera::capture(bool mirror) {
  auto &state = driver();
  std::lock_guard operation(state.operations);
  if (!state.running.load()) return -1;
  const int w = width(), h = height();
  if (w <= 0 || h <= 0) return -1;
  auto *pixels = static_cast<pixel::native_t *>(heap_caps_aligned_alloc(128, std::size_t(w) * h * sizeof(pixel::native_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!pixels) return -1;
  auto ready = xSemaphoreCreateBinary();
  if (!ready) { std::free(pixels); return -1; }
  {
    std::lock_guard guard(state.photoLock);
    state.ready = ready;
    state.photo = pixels;
  }
  const bool received = xSemaphoreTake(ready, pdMS_TO_TICKS(1000)) == pdTRUE;
  {
    std::lock_guard guard(state.photoLock);
    state.photo = nullptr;
    state.ready = nullptr;
  }
  vSemaphoreDelete(ready);
  if (!received) { std::free(pixels); return -1; }
  if (mirror) for (int y = 0; y < h; ++y) std::reverse(pixels + y*w, pixels + (y+1)*w);
  const int image = gea::framework::graphics::ImageStore::instance().registerBuffer(pixels, w, h, -1, true);
  if (image < 0) std::free(pixels);
  return image;
}
bool Camera::startRecording(const std::string &path, double fps) { return driver().startClip(path, fps); }
double Camera::stopRecording() { return driver().stopClip(); }
bool Camera::isRecording() {
  auto &state = driver();
  std::lock_guard guard(state.clipLock);
  return state.clip != nullptr;
}
void Camera::setFlash(const std::string &mode) {
  auto &state = driver();
  std::lock_guard operation(state.operations);
  if (!state.camera) return;
  if (mode == "on" || mode == "torch") mosaico_camera_flash_trigger(state.camera);
  else mosaico_camera_flash_stop(state.camera);
}
void Camera::setMirror(bool mirror) { driver().mirror.store(mirror); }
void Camera::setZoom(double factor) {
  if (std::isfinite(factor)) driver().zoomPercent.store(int(100 * std::clamp(factor, 1.0, 3.0)));
}
void Camera::setExposure(const std::string &, double bias, double, double) {
  // SC101IOT has no manual exposure control in this BSP. Offset digital
  // luma while leaving the sensor in automatic mode.
  if (std::isfinite(bias)) driver().brightness.store(int(24 * std::clamp(bias, -2.0, 2.0)));
}
void Camera::setWhiteBalance(const std::string &, double, double) {}
void Camera::setFocus(const std::string &, double, double) {}
void Camera::setTorch(const std::string &mode, double) { setFlash(mode); }
} // namespace gea::platform::camera

#else
// Apps without the camera binding do not download or link DVP/BSP components.
namespace gea::platform::camera {
bool Camera::isAvailable() { return false; }
bool Camera::hasPermission() { return false; }
bool Camera::requestPermission() { return false; }
bool Camera::open(const std::string &, int, int) { return false; }
void Camera::close() {}
bool Camera::isOpen() { return false; }
int Camera::width() { return 0; }
int Camera::height() { return 0; }
int Camera::orientation() { return 0; }
Facing Camera::currentFacing() { return Facing::External; }
std::string Camera::currentFacingString() { return "external"; }
int Camera::deviceCount() { return 0; }
DeviceInfo Camera::deviceAt(int) { return {}; }
void Camera::drawPreview(int, int, int, int) {}
int Camera::previewMode() { return 0; }
bool Camera::fillPreview(gea::framework::graphics::pixel::native_t *, int, int, int, bool) { return false; }
void Camera::positionPreviewLayer(int, int, int, int) {}
void Camera::hidePreviewLayer() {}
void Camera::presentNativeOverlay() {}
int Camera::capture(bool) { return -1; }
bool Camera::startRecording(const std::string &, double) { return false; }
double Camera::stopRecording() { return -1; }
bool Camera::isRecording() { return false; }
void Camera::setFlash(const std::string &) {}
void Camera::setZoom(double) {}
void Camera::setMirror(bool) {}
void Camera::setExposure(const std::string &, double, double, double) {}
void Camera::setWhiteBalance(const std::string &, double, double) {}
void Camera::setFocus(const std::string &, double, double) {}
void Camera::setTorch(const std::string &, double) {}
} // namespace gea::platform::camera
#endif
