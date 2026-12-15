#include "touch.h"

#include "board.h"
#include "display.h"
#include "i2c.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <mutex>

#include "driver/i2c_master.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

using gea::platform::touch::Phase;
using gea::platform::touch::Touchscreen;
constexpr char kTag[] = "cst820";
i2c_master_dev_handle_t device = nullptr;
Touchscreen::Observer observer = nullptr;
Touchscreen::PointerObserver pointerObserver = nullptr;
bool pressed = false;
std::atomic<bool> secondPressed{false};
int secondX = 0;
int secondY = 0;
int cachedX = 0;
int cachedY = 0;
int latestMs = 0;
int latestX = 0;
int latestY = 0;
bool moveQueued = false;
TaskHandle_t touchTask = nullptr;
std::atomic<bool> reportPending{false};
std::uint32_t lastReport = 0;

std::atomic<bool> injectedGestureActive{false};
std::mutex streamMutex;
std::mutex cacheMutex;

void IRAM_ATTR touchInterrupt(void*) {
  reportPending.store(true, std::memory_order_release);
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(touchTask, &woken);
  portYIELD_FROM_ISR(woken);
}

void notify(Phase phase, bool touching, int x, int y, int pointer = 0) {
  Touchscreen::Observer currentObserver;
  Touchscreen::PointerObserver currentPointerObserver;
  {
    const std::lock_guard<std::mutex> guard(cacheMutex);
    currentObserver = observer;
    currentPointerObserver = pointerObserver;
  }
  if (currentPointerObserver) {
    currentPointerObserver(phase, touching, x, y, pointer);
  } else if (!pointer && currentObserver) {
    currentObserver(phase, touching, x, y);
  }
}

void updateSecond(bool active, int x, int y) {
  const bool wasActive = secondPressed.load();
  if (!active && !wasActive) return;
  if (active && wasActive && x == secondX && y == secondY) return;
  if (active) {
    secondX = x;
    secondY = y;
  }
  secondPressed.store(active);
  notify(!active ? Phase::Up : wasActive ? Phase::Move : Phase::Down, active, secondX, secondY, 1);
}

void update(Phase phase, bool touching, int x, int y) {
  {
    const std::lock_guard<std::mutex> guard(cacheMutex);
    pressed = touching;
    cachedX = x;
    cachedY = y;
    if (phase == Phase::Move) {
      latestX = x;
      latestY = y;
      latestMs = static_cast<int>(esp_timer_get_time() / 1000);
      if (moveQueued) {
        return;
      }
      moveQueued = true;
    }
  }
  // The observer may consume a dropped/coalesced Move immediately.
  notify(phase, touching, x, y);
}

} // namespace

namespace gea::platform::touch {

void Touchscreen::setObserver(Observer next) {
  const std::lock_guard<std::mutex> guard(cacheMutex);
  observer = next;
}

void Touchscreen::setPointerObserver(PointerObserver next) {
  const std::lock_guard<std::mutex> guard(cacheMutex);
  pointerObserver = next;
}

static void readReport();

bool Touchscreen::init() {
  board::startButtons();
  if (device) {
    return true;
  }
  board::resetTouchPanel();
  const auto bus = i2c::Bus::primary();
  if (!bus.available()) {
    return false;
  }
  i2c_device_config_t config = {};
  config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  config.device_address = 0x15;
  config.scl_speed_hz = 100000;
  const auto handle = static_cast<i2c_master_bus_handle_t>(bus.nativeHandle());
  esp_err_t err = i2c_master_probe(handle, config.device_address, 100);
  if (err == ESP_OK) {
    err = i2c_master_bus_add_device(handle, &config, &device);
  }
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "CST820 not found: %s", esp_err_to_name(err));
    return false;
  }
  gpio_config_t interrupt = {};
  interrupt.pin_bit_mask = 1ULL << board::touch.interrupt;
  interrupt.mode = GPIO_MODE_INPUT;
  interrupt.pull_up_en = GPIO_PULLUP_ENABLE;
  interrupt.intr_type = GPIO_INTR_NEGEDGE;
  ESP_ERROR_CHECK(gpio_config(&interrupt));
  err = gpio_install_isr_service(0);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    ESP_ERROR_CHECK(err);
  }
  // The controller overwrites unread samples during long display transfers.
  // Read on INT, with a watchdog for a lost lift while a contact is active.
  auto sample = [](void*) {
    for (;;) {
      int x, y;
      const bool held = Touchscreen::readCached(&x, &y) != 0 || secondPressed.load();
      ulTaskNotifyTake(pdTRUE, held ? pdMS_TO_TICKS(20) : portMAX_DELAY);
      readReport();
    }
  };
  if (xTaskCreatePinnedToCore(sample, "cst820-touch", 4096, nullptr,
                              configMAX_PRIORITIES - 1, &touchTask, 1) != pdPASS) {
    i2c_master_bus_rm_device(device);
    device = nullptr;
    return false;
  }
  ESP_ERROR_CHECK(gpio_isr_handler_add(board::touch.interrupt, touchInterrupt, nullptr));
  xTaskNotifyGive(touchTask);
  ESP_LOGI(kTag, "touch ready (address=0x15, INT=GPIO%d)", board::touch.interrupt);
  return true;
}

static void readReport() {
  if (injectedGestureActive.load(std::memory_order_acquire) || !device) {
    return;
  }
  // Serialize a poll already in progress with the control task's injected
  // Down. During its gesture, leave the hardware IRQ latch untouched.
  const std::lock_guard<std::mutex> guard(streamMutex);
  if (injectedGestureActive.load(std::memory_order_acquire)) {
    return;
  }
  reportPending.exchange(false, std::memory_order_acq_rel);
  const auto now = static_cast<std::uint32_t>(esp_timer_get_time() / 1000);
  const std::uint8_t reg = 0x00;
  std::uint8_t report[13] = {};
  if (i2c_master_transmit_receive(device, &reg, 1, report, sizeof(report), 10) != ESP_OK) {
    // The controller sleeps after idle. A missed final report followed by
    // NACKs must not leave a finger permanently held in the runtime.
    if (now - lastReport >= 60) {
      updateSecond(false, 0, 0);
      if (pressed) update(Phase::Up, false, cachedX, cachedY);
    }
    return;
  }
  lastReport = now;
  // The factory reader stops at 0x06. The second XY record starts at
  // 0x09. YH's upper nibble identifies the finger even if records reorder.
  const int count = std::min(int(report[2] & 15), 2);
  bool active[2] = {};
  int x[2] = {}, y[2] = {};
  for (int i = 0; i < count; ++i) {
    const auto* point = report + 3 + 6 * i;
    const int event = point[0] >> 6;
    const int id = point[2] >> 4;
    if (id > 1 || (event != 0 && event != 2)) continue;
    active[id] = true;
    x[id] = std::clamp(((point[0] & 15) << 8) | point[1], 0, display::kWidth - 1);
    y[id] = std::clamp(((point[2] & 15) << 8) | point[3], 0, display::kHeight - 1);
  }
  if (!active[0]) {
    if (pressed) update(Phase::Up, false, cachedX, cachedY);
  } else if (!pressed) {
    update(Phase::Down, true, x[0], y[0]);
  } else if (x[0] != cachedX || y[0] != cachedY) {
    update(Phase::Move, true, x[0], y[0]);
  }
  updateSecond(active[1], x[1], y[1]);
}

int Touchscreen::read(int* x, int* y) {
  return readCached(x, y);
}

int Touchscreen::readCached(int* x, int* y) {
  const std::lock_guard<std::mutex> guard(cacheMutex);
  if (x) {
    *x = cachedX;
  }
  if (y) {
    *y = cachedY;
  }
  return pressed ? 1 : 0;
}

void Touchscreen::consumeLatestMove(int* x, int* y) {
  (void)consumeTimedMove(x, y, 0);
}

int Touchscreen::consumeTimedMove(int* x, int* y, int queuedMs) {
  const std::lock_guard<std::mutex> guard(cacheMutex);
  const int stamp = moveQueued ? latestMs : queuedMs;
  moveQueued = false;
  if (x) {
    *x = latestX;
  }
  if (y) {
    *y = latestY;
  }
  return stamp;
}

void Touchscreen::injectEvent(Phase phase, bool touching, int x, int y) {
  const std::lock_guard<std::mutex> guard(streamMutex);
  if (phase == Phase::Down) {
    updateSecond(false, 0, 0);
    injectedGestureActive.store(true, std::memory_order_release);
  }
  update(phase, touching, x, y);
  if (phase == Phase::Up) {
    // Publish the Up before letting hardware reports resume the stream.
    injectedGestureActive.store(false, std::memory_order_release);
    if (touchTask && reportPending.load(std::memory_order_acquire)) xTaskNotifyGive(touchTask);
  }
}

} // namespace gea::platform::touch
