#pragma once

#include <cstddef>
#include <cstdint>

#include "chip_bindings/displays/qspi_panel.h"

namespace gea::platform::esp32::chip_bindings::gc9b72
{

  // GC9B72 360x360 round LCD on a QSPI bus, driven through spi_master itself
  // rather than esp_lcd: the opcode and command travel in each transaction's
  // command and address phases, so a window and its pixels are three queued
  // transactions and nothing waits for the previous strip to leave the wire.
  class Panel final : public displays::QspiPanel
  {
  public:
    static Panel &instance();

    bool initialized() const override { return ready_; }
    esp_err_t init(const displays::QspiPanelConfig &config) override;
    esp_err_t setDisplayOn(bool enabled) override;
    esp_err_t setBrightness(int brightnessPercent) override;
    esp_err_t setSleep(bool sleep) override;
    std::size_t columnTransferLimit() const override { return maxTransferBytes_; }
    esp_err_t drawBitmap(int x0, int y0, int x1Exclusive, int y1Exclusive, const void *pixels) override;
    esp_err_t setWindow(int x0, int y0, int x1, int y1) override;
    esp_err_t txColor(int command, const void *color, std::size_t colorSize) override;
    esp_err_t beginColorStream(int command) override;
    esp_err_t queueColorStreamData(const void *color, std::size_t colorSize, bool keepCsActiveAfter, bool signalCompletion) override;
    void endColorStream() override;
    esp_err_t setTearScanline(int line) override;

  private:
    struct Transaction
    {
      spi_transaction_ext_t spi;
      Panel *owner;
      bool signals;
    };

    Panel() = default;

    static void transactionDone(spi_transaction_t *transaction);

    esp_err_t initBacklight();
    esp_err_t drain();
    Transaction *nextTransaction(esp_err_t &err);
    esp_err_t queue(Transaction *transaction);
    // A command with up to 32 parameter bytes, on the wire when this returns.
    esp_err_t sendCommand(std::uint8_t command, const std::uint8_t *data = nullptr, std::size_t length = 0);
    esp_err_t queueWindowAxis(std::uint8_t command, int first, int last);
    // command < 0 continues the pixels the previous transaction opened.
    esp_err_t queuePixels(int command, const std::uint8_t *data, std::size_t length, bool keepCsActive, bool signals);

    spi_device_handle_t device_ = nullptr;
    Transaction *transactions_ = nullptr;
    std::size_t queueSize_ = 0;
    std::size_t inFlight_ = 0;
    std::size_t next_ = 0;
    std::size_t maxTransferBytes_ = 0;
    esp_lcd_panel_io_color_trans_done_cb_t onColorTransferDone_ = nullptr;
    void *callbackContext_ = nullptr;
    int streamCommand_ = -1;
    bool streaming_ = false;
    bool ready_ = false;
  };

} // namespace gea::platform::esp32::chip_bindings::gc9b72
