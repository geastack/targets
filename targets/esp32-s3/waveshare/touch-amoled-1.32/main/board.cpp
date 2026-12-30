#include "board.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace board = gea::platform::board;

static void pollPowerKey(void *) {
  static bool releasedSinceBoot = false;
  static int64_t pressedAt = 0;
  if (gpio_get_level(board::powerKey)) {
    releasedSinceBoot = true;
    pressedAt = 0;
  } else if (releasedSinceBoot) {
    const auto now = esp_timer_get_time();
    if (!pressedAt) pressedAt = now;
    if (now - pressedAt >= 2'500'000) {
      gpio_set_level(board::batteryEnable, 0);
      releasedSinceBoot = false;
    }
  }
}

void initAmoled132() {
  gpio_set_direction(board::batteryEnable, GPIO_MODE_OUTPUT);
  gpio_set_level(board::batteryEnable, 1);
  gpio_set_direction(board::codecEnable, GPIO_MODE_OUTPUT);
  gpio_set_level(board::codecEnable, 1);
  gpio_set_direction(board::powerKey, GPIO_MODE_INPUT);
  esp_timer_create_args_t args{};
  args.callback = pollPowerKey;
  args.name = "pwr";
  esp_timer_handle_t timer;
  ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 100'000));
}

void board::resetTouchPanel() {
  gpio_set_direction(touch.reset, GPIO_MODE_OUTPUT);
  gpio_set_level(touch.reset, 0);
  vTaskDelay(pdMS_TO_TICKS(10));
  gpio_set_level(touch.reset, 1);
  vTaskDelay(pdMS_TO_TICKS(50));
}
