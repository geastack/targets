// ESP-IDF binding for the GalaxyCore GC9B72 round LCD controller (the VIEWE
// DesKnob's): the QspiPanel surface display.cpp draws through, plus the
// backlight, which on an LCD is a PWM pin rather than a panel command.

#include "chip_bindings/displays/gc9b72.h"

#include "board.h"
#include "displays/gc9b72/gc9b72.h"

#include <algorithm>
#include <cstring>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// The panel is mounted upside down. The controller then mirrors both axes, and
// display.cpp uploads its strips bottom first (see
// GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP): the glass is scanned from the
// picture's last row to its first, and the upload has to run the same way.
#ifndef GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP
#define GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP 0
#endif

#ifndef GEA_BOARD_BACKLIGHT_PIN
#define GEA_BOARD_BACKLIGHT_PIN -1
#endif
#ifndef GEA_BOARD_BACKLIGHT_PWM_HZ
#define GEA_BOARD_BACKLIGHT_PWM_HZ 25000
#endif

namespace gea::platform::esp32::chip_bindings::gc9b72
{

  namespace
  {

    namespace chip = gea::chips::gc9b72;

    constexpr const char *kTag = "gc9b72";
    constexpr std::uint8_t kMemoryAccess =
        GEA_EMBEDDED_DISPLAY_UPLOAD_BOTTOM_UP ? chip::kMirrorX | chip::kMirrorY : 0;

    constexpr ledc_mode_t kBacklightMode = LEDC_LOW_SPEED_MODE;
    constexpr ledc_channel_t kBacklightChannel = LEDC_CHANNEL_0;
    constexpr ledc_timer_t kBacklightTimer = LEDC_TIMER_0;
    constexpr std::uint32_t kBacklightMaxDuty = (1u << 10) - 1;

    // Whole cache lines, so a transfer cut at this size never leaves the next
    // one starting mid-line in a PSRAM framebuffer.
    constexpr std::size_t kTransferAlignment = 64;

    void setCommandPhase(spi_transaction_ext_t &transaction, std::uint8_t opcode, std::uint8_t command)
    {
      transaction.base.cmd = opcode;
      transaction.base.addr = static_cast<std::uint32_t>(command) << 8;
    }

  } // namespace

  Panel &Panel::instance()
  {
    static Panel panel;
    return panel;
  }

  void IRAM_ATTR Panel::transactionDone(spi_transaction_t *transaction)
  {
    const auto *done = reinterpret_cast<const Transaction *>(transaction);
    if (!done->signals || !done->owner->onColorTransferDone_)
      return;
    if (done->owner->onColorTransferDone_(nullptr, nullptr, done->owner->callbackContext_))
      portYIELD_FROM_ISR();
  }

  esp_err_t Panel::init(const displays::QspiPanelConfig &config)
  {
    if (ready_)
      return ESP_OK;

    // Dark until the first frame is in the panel's memory.
    ESP_RETURN_ON_ERROR(initBacklight(), kTag, "backlight setup failed");

    if (!device_)
    {
      spi_bus_config_t bus = {};
      bus.sclk_io_num = config.pinPclk;
      bus.data0_io_num = config.pinData0;
      bus.data1_io_num = config.pinData1;
      bus.data2_io_num = config.pinData2;
      bus.data3_io_num = config.pinData3;
      bus.data4_io_num = -1;
      bus.data5_io_num = -1;
      bus.data6_io_num = -1;
      bus.data7_io_num = -1;
      bus.max_transfer_sz = config.maxTransferBytes;
      bus.flags = SPICOMMON_BUSFLAG_QUAD;
      const esp_err_t busErr = spi_bus_initialize(config.spiHost, &bus, SPI_DMA_CH_AUTO);
      if (busErr != ESP_OK && busErr != ESP_ERR_INVALID_STATE)
        return busErr;

      queueSize_ = static_cast<std::size_t>(std::max(config.transactionQueueDepth, 8));
      transactions_ = static_cast<Transaction *>(
          heap_caps_calloc(queueSize_, sizeof(Transaction), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
      if (!transactions_)
        return ESP_ERR_NO_MEM;

      spi_device_interface_config_t device = {};
      device.command_bits = 8;
      device.address_bits = 24;
      device.mode = 0;
      device.clock_speed_hz = config.qspiPclkHz;
      device.spics_io_num = config.pinCs;
      device.flags = SPI_DEVICE_HALFDUPLEX;
      device.queue_size = static_cast<int>(queueSize_);
      device.post_cb = &Panel::transactionDone;
      ESP_RETURN_ON_ERROR(spi_bus_add_device(config.spiHost, &device, &device_), kTag, "add SPI device failed");

      std::size_t limit = 0;
      ESP_RETURN_ON_ERROR(spi_bus_get_max_transaction_len(config.spiHost, &limit), kTag, "read SPI limit failed");
      maxTransferBytes_ = limit & ~(kTransferAlignment - 1);
      onColorTransferDone_ = config.onColorTransferDone;
      callbackContext_ = config.callbackContext;

      int actualKhz = 0;
      spi_device_get_actual_freq(device_, &actualKhz);
      ESP_LOGI(kTag, "QSPI at %d kHz (requested %d), %u bytes per transfer", actualKhz, config.qspiPclkHz / 1000,
               static_cast<unsigned>(maxTransferBytes_));
    }

    gpio_config_t reset = {};
    reset.pin_bit_mask = 1ULL << (static_cast<unsigned>(config.pinReset) & 63u);
    reset.mode = GPIO_MODE_OUTPUT;
    const auto resetPin = static_cast<gpio_num_t>(config.pinReset);
    ESP_RETURN_ON_ERROR(gpio_config(&reset), kTag, "reset pin setup failed");
    gpio_set_level(resetPin, 0);
    vTaskDelay(pdMS_TO_TICKS(chip::kResetLowMs));
    gpio_set_level(resetPin, 1);
    vTaskDelay(pdMS_TO_TICKS(chip::kResetSettleMs));

    const std::uint8_t pixelFormat = chip::kPixelRgb565;
    ESP_RETURN_ON_ERROR(sendCommand(chip::kMemoryAccess, &kMemoryAccess, 1), kTag, "memory access failed");
    ESP_RETURN_ON_ERROR(sendCommand(chip::kPixelFormat, &pixelFormat, 1), kTag, "pixel format failed");
    for (const auto &entry : chip::kInitCommands)
    {
      ESP_RETURN_ON_ERROR(sendCommand(entry.command, entry.data, entry.length), kTag, "command 0x%02x failed", entry.command);
      if (entry.delayMs)
        vTaskDelay(pdMS_TO_TICKS(entry.delayMs));
    }
    ready_ = true;
    return ESP_OK;
  }

  esp_err_t Panel::initBacklight()
  {
#if GEA_BOARD_BACKLIGHT_PIN >= 0
    ledc_timer_config_t timer = {};
    timer.speed_mode = kBacklightMode;
    timer.timer_num = kBacklightTimer;
    timer.duty_resolution = LEDC_TIMER_10_BIT;
    timer.freq_hz = GEA_BOARD_BACKLIGHT_PWM_HZ;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), kTag, "backlight timer failed");
    ledc_channel_config_t channel = {};
    channel.gpio_num = static_cast<gpio_num_t>(GEA_BOARD_BACKLIGHT_PIN);
    channel.speed_mode = kBacklightMode;
    channel.channel = kBacklightChannel;
    channel.timer_sel = kBacklightTimer;
    return ledc_channel_config(&channel);
#else
    return ESP_OK;
#endif
  }

  esp_err_t Panel::setBrightness(int brightnessPercent)
  {
#if GEA_BOARD_BACKLIGHT_PIN >= 0
    const auto percent = static_cast<std::uint32_t>(std::clamp(brightnessPercent, 0, 100));
    ESP_RETURN_ON_ERROR(ledc_set_duty(kBacklightMode, kBacklightChannel, kBacklightMaxDuty * percent / 100), kTag,
                        "backlight duty failed");
    return ledc_update_duty(kBacklightMode, kBacklightChannel);
#else
    return ESP_OK;
#endif
  }

  esp_err_t Panel::setDisplayOn(bool enabled)
  {
    return ready_ ? sendCommand(enabled ? chip::kDisplayOn : chip::kDisplayOff) : ESP_ERR_INVALID_STATE;
  }

  esp_err_t Panel::setSleep(bool sleep)
  {
    return ready_ ? sendCommand(sleep ? chip::kSleepIn : chip::kSleepOut) : ESP_ERR_INVALID_STATE;
  }

  esp_err_t Panel::setTearScanline(int line)
  {
    if (!ready_)
      return ESP_ERR_INVALID_STATE;
    const auto value = static_cast<std::uint16_t>(std::max(line, 0));
    const std::uint8_t atScanline = 0;
    const std::uint8_t scanline[] = {static_cast<std::uint8_t>(value >> 8), static_cast<std::uint8_t>(value)};
    ESP_RETURN_ON_ERROR(sendCommand(chip::kTearingOn, &atScanline, 1), kTag, "tearing line failed");
    return sendCommand(chip::kTearScanline, scanline, sizeof(scanline));
  }

  esp_err_t Panel::drain()
  {
    while (inFlight_ > 0)
    {
      spi_transaction_t *done = nullptr;
      ESP_RETURN_ON_ERROR(spi_device_get_trans_result(device_, &done, portMAX_DELAY), kTag, "transfer failed");
      inFlight_--;
    }
    return ESP_OK;
  }

  // Transactions complete in the order they were queued, so the oldest slot is
  // the one coming back once the ring is full.
  Panel::Transaction *Panel::nextTransaction(esp_err_t &err)
  {
    err = ESP_OK;
    if (inFlight_ == queueSize_)
    {
      spi_transaction_t *done = nullptr;
      err = spi_device_get_trans_result(device_, &done, portMAX_DELAY);
      if (err != ESP_OK)
        return nullptr;
      inFlight_--;
    }
    Transaction *transaction = &transactions_[next_];
    std::memset(transaction, 0, sizeof(*transaction));
    transaction->owner = this;
    return transaction;
  }

  esp_err_t Panel::queue(Transaction *transaction)
  {
    const esp_err_t err = spi_device_queue_trans(device_, &transaction->spi.base, portMAX_DELAY);
    if (err != ESP_OK)
      return err;
    next_ = (next_ + 1) % queueSize_;
    inFlight_++;
    return ESP_OK;
  }

  esp_err_t Panel::sendCommand(std::uint8_t command, const std::uint8_t *data, std::size_t length)
  {
    ESP_RETURN_ON_ERROR(drain(), kTag, "drain failed");
    esp_err_t err = ESP_OK;
    Transaction *transaction = nextTransaction(err);
    if (!transaction)
      return err;
    // The parameters come from flash, which DMA cannot read.
    alignas(4) std::uint8_t bytes[32];
    if (length > sizeof(bytes))
      return ESP_ERR_INVALID_SIZE;
    setCommandPhase(transaction->spi, chip::kWriteCommandOpcode, command);
    if (length)
    {
      std::memcpy(bytes, data, length);
      transaction->spi.base.tx_buffer = bytes;
      transaction->spi.base.length = length * 8;
    }
    return spi_device_polling_transmit(device_, &transaction->spi.base);
  }

  esp_err_t Panel::queueWindowAxis(std::uint8_t command, int first, int last)
  {
    esp_err_t err = ESP_OK;
    Transaction *transaction = nextTransaction(err);
    if (!transaction)
      return err;
    const auto range = chip::addressRange(first, last);
    setCommandPhase(transaction->spi, chip::kWriteCommandOpcode, command);
    transaction->spi.base.flags = SPI_TRANS_USE_TXDATA;
    transaction->spi.base.length = range.size() * 8;
    std::copy(range.begin(), range.end(), transaction->spi.base.tx_data);
    return queue(transaction);
  }

  esp_err_t Panel::queuePixels(int command, const std::uint8_t *data, std::size_t length, bool keepCsActive, bool signals)
  {
    esp_err_t err = ESP_OK;
    Transaction *transaction = nextTransaction(err);
    if (!transaction)
      return err;
    auto &spi = transaction->spi;
    spi.base.flags = SPI_TRANS_MODE_QIO | (keepCsActive ? SPI_TRANS_CS_KEEP_ACTIVE : 0);
    if (command >= 0)
      setCommandPhase(spi, chip::kWriteColorOpcode, static_cast<std::uint8_t>(command));
    else
      spi.base.flags |= SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR; // zero bits of either
    // Without the flag the SPI driver copies a PSRAM source into an
    // internal-RAM bounce buffer it allocates for every transfer.
    if (esp_ptr_external_ram(data))
      spi.base.flags |= SPI_TRANS_DMA_USE_PSRAM;
    spi.base.tx_buffer = data;
    spi.base.length = length * 8;
    transaction->signals = signals;
    return queue(transaction);
  }

  esp_err_t Panel::setWindow(int x0, int y0, int x1, int y1)
  {
    if (!ready_ || streaming_)
      return ESP_ERR_INVALID_STATE;
    ESP_RETURN_ON_ERROR(queueWindowAxis(chip::kColumnAddress, x0, x1), kTag, "columns failed");
    return queueWindowAxis(chip::kRowAddress, y0, y1);
  }

  // Cut at whole rows, each piece its own window: only one transaction then
  // holds the chip select, so the bus is never claimed and the pieces chain in
  // the SPI interrupt behind whatever is still being sent.
  esp_err_t Panel::drawBitmap(int x0, int y0, int x1Exclusive, int y1Exclusive, const void *pixels)
  {
    if (!ready_ || streaming_)
      return ESP_ERR_INVALID_STATE;
    if (!pixels || x1Exclusive <= x0 || y1Exclusive <= y0)
      return ESP_ERR_INVALID_ARG;
    const std::size_t rowBytes = static_cast<std::size_t>(x1Exclusive - x0) * 2;
    const int rowsPerTransfer = static_cast<int>(maxTransferBytes_ / rowBytes);
    if (rowsPerTransfer <= 0)
      return ESP_ERR_INVALID_SIZE;
    const auto *data = static_cast<const std::uint8_t *>(pixels);
    ESP_RETURN_ON_ERROR(queueWindowAxis(chip::kColumnAddress, x0, x1Exclusive - 1), kTag, "columns failed");
    for (int row = y0; row < y1Exclusive;)
    {
      const int rows = std::min(rowsPerTransfer, y1Exclusive - row);
      ESP_RETURN_ON_ERROR(queueWindowAxis(chip::kRowAddress, row, row + rows - 1), kTag, "rows failed");
      ESP_RETURN_ON_ERROR(queuePixels(chip::kMemoryWrite, data, rowBytes * rows, false, row + rows == y1Exclusive), kTag,
                          "pixels failed");
      data += rowBytes * rows;
      row += rows;
    }
    return ESP_OK;
  }

  esp_err_t Panel::txColor(int command, const void *color, std::size_t colorSize)
  {
    ESP_RETURN_ON_ERROR(beginColorStream(command), kTag, "stream failed");
    const esp_err_t err = queueColorStreamData(color, colorSize, false, true);
    endColorStream();
    return err;
  }

  esp_err_t Panel::beginColorStream(int command)
  {
    if (!ready_ || streaming_)
      return ESP_ERR_INVALID_STATE;
    // Several transactions share one chip select below, which the SPI driver
    // allows only while the bus is held.
    ESP_RETURN_ON_ERROR(spi_device_acquire_bus(device_, portMAX_DELAY), kTag, "acquire SPI bus failed");
    streamCommand_ = command;
    streaming_ = true;
    return ESP_OK;
  }

  esp_err_t Panel::queueColorStreamData(const void *color, std::size_t colorSize, bool keepCsActiveAfter, bool signalCompletion)
  {
    if (!streaming_)
      return ESP_ERR_INVALID_STATE;
    if (!color || !colorSize)
      return ESP_ERR_INVALID_ARG;
    const auto *data = static_cast<const std::uint8_t *>(color);
    while (colorSize > 0)
    {
      const std::size_t length = std::min(colorSize, maxTransferBytes_);
      const bool last = length == colorSize;
      ESP_RETURN_ON_ERROR(queuePixels(streamCommand_, data, length, !last || keepCsActiveAfter, last && signalCompletion), kTag,
                          "stream pixels failed");
      streamCommand_ = -1;
      data += length;
      colorSize -= length;
    }
    return ESP_OK;
  }

  void Panel::endColorStream()
  {
    if (!streaming_)
      return;
    spi_device_release_bus(device_);
    streaming_ = false;
  }

} // namespace gea::platform::esp32::chip_bindings::gc9b72

namespace gea::platform::esp32::chip_bindings::displays
{

  QspiPanel &qspiPanel()
  {
    return gc9b72::Panel::instance();
  }

  const char *qspiPanelDriverName()
  {
    return "GC9B72";
  }

} // namespace gea::platform::esp32::chip_bindings::displays
