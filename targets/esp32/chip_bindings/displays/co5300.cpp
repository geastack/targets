#include "chip_bindings/displays/co5300.h"

#include "displays/co5300/co5300.h"

#if GEA_CUSTOM_QSPI_PANEL_CONFIG
#include "gea_qspi_panel_config.h"
#endif
#include "services/comparison_upload_capture.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_err.h"
// IDF 6.0 no longer pulls FreeRTOS transitively through the esp_lcd/spi headers,
// so portMAX_DELAY (used in the SPI transaction calls below) needs an explicit
// include.
#include "freertos/FreeRTOS.h"
#include "esp_lcd_co5300.h"
#include "esp_lcd_panel_io_interface.h"
#include "esp_lcd_panel_commands.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "esp_memory_utils.h"

#ifndef GEA_EMBEDDED_CO5300_SPI_MANUAL_DMA_ALIGN_FLAG
#define GEA_EMBEDDED_CO5300_SPI_MANUAL_DMA_ALIGN_FLAG 0
#endif

#ifndef GEA_EMBEDDED_CO5300_SPI_DMA_ALIGN_BYTES
#define GEA_EMBEDDED_CO5300_SPI_DMA_ALIGN_BYTES 64
#endif

namespace gea::platform::esp32::chip_bindings::co5300
{

  namespace
  {

    constexpr const char *kTag = "co5300";
#ifdef GEA_QSPI_PANEL_X_GAP
    constexpr int kPanelXGap = GEA_QSPI_PANEL_X_GAP;
#else
    constexpr int kPanelXGap = gea::chips::co5300::kPanelXGap;
#endif
#ifdef GEA_QSPI_PANEL_Y_GAP
    constexpr int kPanelYGap = GEA_QSPI_PANEL_Y_GAP;
#else
    constexpr int kPanelYGap = gea::chips::co5300::kPanelYGap;
#endif


#if GEA_EMBEDDED_CO5300_STOPWATCH_INIT
    // M5StopWatch-UserDemo/main/hal/hal_display.cpp uses a different sequence
    // from Waveshare. Its viewport starts six columns into 480x480 GRAM.
    static const std::uint8_t kStopwatchC4[] = {0x80};
    static const std::uint8_t kStopwatch3a[] = {0x55};
    static const std::uint8_t kStopwatch35[] = {0x80};
    static const std::uint8_t kStopwatch44[] = {0x01, 0xD2};
    static const std::uint8_t kStopwatch53[] = {0x20};
    static const std::uint8_t kStopwatch36[] = {0x00};
    static const std::uint8_t kStopwatch51[] = {0xA0};
    static const co5300_lcd_init_cmd_t kStopwatchInitCommands[] = {
        {0x11, nullptr, 0, 150},
        {0xC4, kStopwatchC4, sizeof(kStopwatchC4), 0},
        {0x3A, kStopwatch3a, sizeof(kStopwatch3a), 0},
        {0x35, kStopwatch35, sizeof(kStopwatch35), 0},
        {0x44, kStopwatch44, sizeof(kStopwatch44), 0},
        {0x53, kStopwatch53, sizeof(kStopwatch53), 0},
        {0x20, nullptr, 0, 0},
        {0x36, kStopwatch36, sizeof(kStopwatch36), 0},
        {0x51, kStopwatch51, sizeof(kStopwatch51), 0},
        {0x29, nullptr, 0, 0},
    };
#endif

#if GEA_EMBEDDED_CO5300_WAVESHARE_175_INIT || GEA_EMBEDDED_CO5300_WAVESHARE_132_INIT
#if GEA_EMBEDDED_CO5300_WAVESHARE_175_INIT
    static const std::uint8_t kCmdFe20[] = {0x20};
    static const std::uint8_t kCmd19[] = {0x10};
    static const std::uint8_t kCmd1c[] = {0xA0};
#endif
    static const std::uint8_t kCmdFe00[] = {0x00};
    static const std::uint8_t kCmdC4[] = {0x80};
    static const std::uint8_t kCmd3a[] = {0x55};
    static const std::uint8_t kCmd35[] = {0x00};
    static const std::uint8_t kCmd53[] = {0x20};
    static const std::uint8_t kCmd51[] = {0xFF};
    static const std::uint8_t kCmd63[] = {0xFF};
    static const std::uint8_t kCmd2a[] = {0x00, 0x06, 0x01, 0xD7};
    static const std::uint8_t kCmd2b[] = {0x00, 0x00, 0x01, 0xD1};

    static const co5300_lcd_init_cmd_t kWaveshareRoundInitCommands[] = {
#if GEA_EMBEDDED_CO5300_WAVESHARE_175_INIT
        {0xFE, kCmdFe20, sizeof(kCmdFe20), 0},
        {0x19, kCmd19, sizeof(kCmd19), 0},
        {0x1C, kCmd1c, sizeof(kCmd1c), 0},
#endif
        {0xFE, kCmdFe00, sizeof(kCmdFe00), 0},
        {0xC4, kCmdC4, sizeof(kCmdC4), 0},
        {0x3A, kCmd3a, sizeof(kCmd3a), 0},
        {0x35, kCmd35, sizeof(kCmd35), 0},
        {0x53, kCmd53, sizeof(kCmd53), 0},
        {0x51, kCmd51, sizeof(kCmd51), 0},
        {0x63, kCmd63, sizeof(kCmd63), 0},
        {0x2A, kCmd2a, sizeof(kCmd2a), 0},
#if GEA_EMBEDDED_CO5300_WAVESHARE_132_INIT
        {0x2B, kCmd2b, sizeof(kCmd2b), 0},
        {0x11, nullptr, 0, 100},
#else
        {0x2B, kCmd2b, sizeof(kCmd2b), 600},
        {0x11, nullptr, 0, 600},
#endif
        {0x29, nullptr, 0, 0},
    };
#endif

#if GEA_EMBEDDED_CO5300_MOSAICO_INIT
    // ESP-Mosaico 480x480 panel, transcribed from the board's own BSP
    // (esp-mosaico-bsp components/esp-mosaico-bsp/onboard/display.c,
    // s_vendor_init). Sleep Out comes first here, unlike the Waveshare 1.75
    // sequence, and the window spans the full 480 columns with no gap.
    static const std::uint8_t kMosaicoFe20[] = {0x20};
    static const std::uint8_t kMosaico19[] = {0x10};
    static const std::uint8_t kMosaico1c[] = {0xA0};
    static const std::uint8_t kMosaicoFe00[] = {0x00};
    static const std::uint8_t kMosaicoC4[] = {0x80};
    static const std::uint8_t kMosaico3a[] = {0x55};
    static const std::uint8_t kMosaico35[] = {0x00};
    static const std::uint8_t kMosaico53[] = {0x20};
    static const std::uint8_t kMosaico51[] = {0xFF};
    static const std::uint8_t kMosaico63[] = {0xFF};
    static const std::uint8_t kMosaico2a[] = {0x00, 0x00, 0x01, 0xDF};
    static const std::uint8_t kMosaico2b[] = {0x00, 0x00, 0x01, 0xDF};

    static const co5300_lcd_init_cmd_t kMosaicoInitCommands[] = {
        {0x11, nullptr, 0, 600},
        {0xFE, kMosaicoFe20, sizeof(kMosaicoFe20), 0},
        {0x19, kMosaico19, sizeof(kMosaico19), 0},
        {0x1C, kMosaico1c, sizeof(kMosaico1c), 0},
        {0xFE, kMosaicoFe00, sizeof(kMosaicoFe00), 0},
        {0xC4, kMosaicoC4, sizeof(kMosaicoC4), 0},
        {0x3A, kMosaico3a, sizeof(kMosaico3a), 0},
        {0x35, kMosaico35, sizeof(kMosaico35), 0},
        {0x53, kMosaico53, sizeof(kMosaico53), 0},
        {0x51, kMosaico51, sizeof(kMosaico51), 0},
        {0x63, kMosaico63, sizeof(kMosaico63), 0},
        {0x2A, kMosaico2a, sizeof(kMosaico2a), 0},
        {0x2B, kMosaico2b, sizeof(kMosaico2b), 0},
        {0x29, nullptr, 0, 600},
    };
#endif

    esp_lcd_panel_handle_t panelHandle(void *panel)
    {
      return static_cast<esp_lcd_panel_handle_t>(panel);
    }

    esp_lcd_panel_io_handle_t panelIoHandle(void *panelIo)
    {
      return static_cast<esp_lcd_panel_io_handle_t>(panelIo);
    }

    struct LcdSpiTransDescriptor
    {
      spi_transaction_t base;
      struct
      {
        unsigned int dc_gpio_level : 1;
        unsigned int en_trans_done_cb : 1;
      } flags;
    };

    struct EspLcdPanelIoSpiPrivate
    {
      esp_lcd_panel_io_t base;
      spi_device_handle_t spiDev;
      std::size_t spiTransMaxBytes;
      int dcGpioNum;
      esp_lcd_panel_io_color_trans_done_cb_t onColorTransDone;
      void *userCtx;
      std::size_t queueSize;
      std::size_t numTransInflight;
      int lcdCmdBits;
      int lcdParamBits;
      std::uint8_t csEnaPretrans;
      std::uint8_t csEnaPosttrans;
      struct
      {
        unsigned int dcCmdLevel : 1;
        unsigned int dcDataLevel : 1;
        unsigned int dcParamLevel : 1;
        unsigned int octalMode : 1;
        unsigned int quadMode : 1;
      } flags;
      LcdSpiTransDescriptor transPool[1];
    };

    static_assert(offsetof(LcdSpiTransDescriptor, base) == 0,
                  "LCD SPI transaction descriptor must begin with spi_transaction_t");
    static_assert(offsetof(EspLcdPanelIoSpiPrivate, base) == 0,
                  "ESP LCD SPI private IO must begin with esp_lcd_panel_io_t");

    EspLcdPanelIoSpiPrivate *spiPanelIo(void *panelIo)
    {
      return reinterpret_cast<EspLcdPanelIoSpiPrivate *>(panelIoHandle(panelIo));
    }

    LcdSpiTransDescriptor *transDescriptorAt(EspLcdPanelIoSpiPrivate *io, std::size_t index)
    {
      auto *pool = reinterpret_cast<LcdSpiTransDescriptor *>(
          reinterpret_cast<std::uint8_t *>(io) + offsetof(EspLcdPanelIoSpiPrivate, transPool));
      return &pool[index];
    }

    void prepareCommandBuffer(int &command, int commandBits)
    {
      if (commandBits <= 8)
        return;
      auto *bytes = reinterpret_cast<std::uint8_t *>(&command);
      const int byteCount = commandBits / 8;
      for (int left = 0, right = byteCount - 1; left < right; left++, right--)
      {
        const std::uint8_t tmp = bytes[left];
        bytes[left] = bytes[right];
        bytes[right] = tmp;
      }
    }

    esp_err_t drainInflight(EspLcdPanelIoSpiPrivate *io)
    {
      spi_transaction_t *spiTrans = nullptr;
      const std::size_t inflight = io->numTransInflight;
      for (std::size_t i = 0; i < inflight; i++)
      {
        const esp_err_t ret = spi_device_get_trans_result(io->spiDev, &spiTrans, portMAX_DELAY);
        if (ret != ESP_OK)
          return ret;
        io->numTransInflight--;
      }
      return ESP_OK;
    }

    LcdSpiTransDescriptor *nextQueuedDescriptor(EspLcdPanelIoSpiPrivate *io, esp_err_t &ret)
    {
      if (io->numTransInflight < io->queueSize)
      {
        ret = ESP_OK;
        return transDescriptorAt(io, io->numTransInflight);
      }

      spi_transaction_t *spiTrans = nullptr;
      ret = spi_device_get_trans_result(io->spiDev, &spiTrans, portMAX_DELAY);
      if (ret != ESP_OK)
        return nullptr;
      io->numTransInflight--;
      return reinterpret_cast<LcdSpiTransDescriptor *>(spiTrans);
    }

  } // namespace

  Panel &Panel::instance()
  {
    // Reached for every flush window; see DisplayBackend::instance().
    static std::atomic<Panel *> ready{nullptr};
    if (auto *panel = ready.load(std::memory_order_acquire)) return *panel;
    static Panel panel;
    ready.store(&panel, std::memory_order_release);
    return panel;
  }

  bool Panel::initialized() const
  {
    return panel_ && panelIo_;
  }

  esp_err_t Panel::init(const PanelConfig &config)
  {
    if (initialized())
      return ESP_OK;

    spi_bus_config_t busConfig = {};
    busConfig.data0_io_num = config.pinData0;
    busConfig.data1_io_num = config.pinData1;
    busConfig.sclk_io_num = config.pinPclk;
    busConfig.data2_io_num = config.pinData2;
    busConfig.data3_io_num = config.pinData3;
    busConfig.data4_io_num = -1;
    busConfig.data5_io_num = -1;
    busConfig.data6_io_num = -1;
    busConfig.data7_io_num = -1;
    busConfig.max_transfer_sz = config.maxTransferBytes;

    const esp_err_t busErr = spi_bus_initialize(config.spiHost, &busConfig, SPI_DMA_CH_AUTO);
    if (busErr != ESP_OK && busErr != ESP_ERR_INVALID_STATE)
    {
      ESP_LOGE(kTag, "SPI bus init failed: %s", esp_err_to_name(busErr));
      return busErr;
    }

    esp_lcd_panel_io_handle_t ioHandle = nullptr;
    // Open-code CO5300_PANEL_IO_QSPI_CONFIG: under IDF 6.0 esp_lcd_panel_io_spi_config_t's
    // cs_gpio_num/dc_gpio_num are gpio_num_t, but the component's macro hard-codes
    // `.dc_gpio_num = -1` (an int literal) which is an invalid int->gpio_num_t
    // conversion in C++. Build it by hand with GPIO_NUM_NC instead.
    esp_lcd_panel_io_spi_config_t ioConfig = {};
    ioConfig.cs_gpio_num = static_cast<gpio_num_t>(config.pinCs);
    ioConfig.dc_gpio_num = GPIO_NUM_NC;
    ioConfig.spi_mode = 0;
    ioConfig.pclk_hz = config.qspiPclkHz;
    ioConfig.trans_queue_depth = config.transactionQueueDepth;
    ioConfig.on_color_trans_done = config.onColorTransferDone;
    ioConfig.user_ctx = config.callbackContext;
    ioConfig.lcd_cmd_bits = 32;
    ioConfig.lcd_param_bits = 8;
    ioConfig.flags.quad_mode = true;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi(config.spiHost, &ioConfig, &ioHandle), kTag, "create panel io failed");
    panelIo_ = ioHandle;

    {
      // The requested pclk is not what the SPI driver necessarily achieves —
      // log the negotiated clock so link-throughput math uses reality.
      auto *io = spiPanelIo(panelIo_);
      int actualFreqKhz = 0;
      if (spi_device_get_actual_freq(io->spiDev, &actualFreqKhz) == ESP_OK)
        ESP_LOGI(kTag, "SPI actual clock: %d kHz (requested %d), trans max %u bytes, queue %u",
                 actualFreqKhz, config.qspiPclkHz, static_cast<unsigned>(io->spiTransMaxBytes),
                 static_cast<unsigned>(io->queueSize));
    }

    co5300_vendor_config_t vendorConfig = {};
#if GEA_EMBEDDED_CO5300_STOPWATCH_INIT
    vendorConfig.init_cmds = kStopwatchInitCommands;
    vendorConfig.init_cmds_size = sizeof(kStopwatchInitCommands) / sizeof(kStopwatchInitCommands[0]);
#endif
#if GEA_EMBEDDED_CO5300_WAVESHARE_175_INIT || GEA_EMBEDDED_CO5300_WAVESHARE_132_INIT
    vendorConfig.init_cmds = kWaveshareRoundInitCommands;
    vendorConfig.init_cmds_size = sizeof(kWaveshareRoundInitCommands) / sizeof(kWaveshareRoundInitCommands[0]);
#endif
#if GEA_EMBEDDED_CO5300_MOSAICO_INIT
    vendorConfig.init_cmds = kMosaicoInitCommands;
    vendorConfig.init_cmds_size = sizeof(kMosaicoInitCommands) / sizeof(kMosaicoInitCommands[0]);
#endif
#if GEA_QSPI_PANEL_HAS_INIT_COMMANDS
    static const auto customInitCommands = gea::platform::custom_panel::initCommands<co5300_lcd_init_cmd_t>();
    vendorConfig.init_cmds = customInitCommands.data();
    vendorConfig.init_cmds_size = customInitCommands.size();
#endif
    vendorConfig.flags.use_qspi_interface = 1;

    esp_lcd_panel_dev_config_t panelConfig = {};
    panelConfig.reset_gpio_num = static_cast<gpio_num_t>(config.pinReset);
    panelConfig.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    panelConfig.bits_per_pixel = 16;
    panelConfig.vendor_config = &vendorConfig;

    esp_lcd_panel_handle_t panelHandleValue = nullptr;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_co5300(ioHandle, &panelConfig, &panelHandleValue), kTag, "create panel failed");
    panel_ = panelHandleValue;

    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(panelHandle(panel_)), kTag, "panel reset failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(panelHandle(panel_)), kTag, "panel init failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_set_gap(panelHandle(panel_), kPanelXGap, kPanelYGap),
                        kTag,
                        "panel gap failed");
    return ESP_OK;
  }

  esp_err_t Panel::setDisplayOn(bool enabled)
  {
    if (!panel_)
      return ESP_ERR_INVALID_STATE;
    return esp_lcd_panel_disp_on_off(panelHandle(panel_), enabled);
  }

  esp_err_t Panel::setBrightness(int brightnessPercent)
  {
    if (!panel_)
      return ESP_ERR_INVALID_STATE;
    if (brightnessPercent < 0)
      brightnessPercent = 0;
    if (brightnessPercent > 100)
      brightnessPercent = 100;
    return esp_lcd_panel_co5300_set_brightness(panelHandle(panel_), static_cast<std::uint8_t>(brightnessPercent));
  }

  // HBM is a SEPARATE command from the brightness registers, which is why
  // loading 0x63 alone changes nothing: 0x51 holds the normal-mode brightness,
  // 0x63 holds the value used WHILE HBM is active, and 0x66 (HBMEN, datasheet
  // 7.5.49) is the only thing that switches between them. Bit D[1] is the enable;
  // every other bit is reserved. Note that 0x53 (WRCTRLD) has no HBM bit at all
  // -- only BCTRL (D[5]) and DD (D[3]) -- so "write 0x53 with a bigger value" is
  // a dead end on this controller.
  //
  // The panel ships an Automatic Current Limit block (0x55/0x56) whose stated
  // purpose is to protect AMOLED lifetime, and the datasheet documents no duty
  // cycle for HBM, so treat this as a sunlight boost to switch on and off, not
  // as a brightness setting to leave on.
  esp_err_t Panel::setHighBrightnessMode(bool enabled)
  {
    if (!panelIo_)
      return ESP_ERR_INVALID_STATE;
    const std::uint8_t hbm[] = {static_cast<std::uint8_t>(enabled ? 0x02 : 0x00)};
    return txParam(0x66, hbm, sizeof(hbm));
  }

  // Plain SLPIN/SLPOUT through the panel IO, not esp_lcd_panel_disp_sleep():
  // esp_lcd_co5300 2.2 follows SLPIN with deep standby (DSTBON) whenever a reset
  // pin is wired, which drops GRAM and forces a hardware reset plus the whole
  // init sequence on wake. Ordinary sleep keeps GRAM, so wake is SLPOUT + settle.
  esp_err_t Panel::setSleep(bool sleep)
  {
    if (!panelIo_)
      return ESP_ERR_INVALID_STATE;
    return txParam(sleep ? 0x10 : 0x11, nullptr, 0);
  }

  esp_err_t Panel::drawBitmap(int x0, int y0, int x1Exclusive, int y1Exclusive,
                              const void* pixels) {
    if (!panel_) {
      return ESP_ERR_INVALID_STATE;
    }
    const auto err =
        esp_lcd_panel_draw_bitmap(panelHandle(panel_), x0, y0, x1Exclusive, y1Exclusive, pixels);
#if GEA_EMBEDDED_COMPARISON_BENCHMARK
    if (err == ESP_OK) {
      gea::platform::comparison::upload::window(x0, y0, x1Exclusive - 1, y1Exclusive - 1);
      gea::platform::comparison::upload::submitted(pixels, std::size_t(x1Exclusive - x0) *
                                                               (y1Exclusive - y0) * 2);
    } else {
      gea::platform::comparison::upload::failed();
    }
#endif
    return err;
  }

  std::size_t Panel::columnTransferLimit() const
  {
    return panelIo_ ? spiPanelIo(panelIo_)->spiTransMaxBytes : 0;
  }

  esp_err_t Panel::beginColumns()
  {
    if (!panelIo_ || colorStreamActive_) return ESP_ERR_INVALID_STATE;
    auto *io = spiPanelIo(panelIo_);
    if (!io->flags.quadMode || io->dcGpioNum >= 0 || io->lcdCmdBits != 32)
      return ESP_OK;
    return spi_device_acquire_bus(io->spiDev, portMAX_DELAY);
  }

  void Panel::endColumns()
  {
    auto *io = spiPanelIo(panelIo_);
    if (io->flags.quadMode && io->dcGpioNum < 0 && io->lcdCmdBits == 32)
      spi_device_release_bus(io->spiDev);
  }

  // Column strips all cover the same rows. Program RASET once at the
  // start of each frame. On QSPI there is no D/C pin, so the four-byte
  // command and its four parameters form a single SPI transaction.
  esp_err_t Panel::drawColumns(int x, int w, int height, const void *pixels)
  {
    if (!panelIo_ || colorStreamActive_) return ESP_ERR_INVALID_STATE;
    auto *io = spiPanelIo(panelIo_);
    if (!io->flags.quadMode || io->dcGpioNum >= 0 || io->lcdCmdBits != 32)
      return drawBitmap(x, 0, x + w, height, pixels);
    auto err = drainInflight(io);
    const auto window = gea::chips::co5300::CommandSet::addressWindow(
        x + kPanelXGap - gea::chips::co5300::kPanelXGap, kPanelYGap - gea::chips::co5300::kPanelYGap,
        x + w - 1 + kPanelXGap - gea::chips::co5300::kPanelXGap, height - 1 + kPanelYGap - gea::chips::co5300::kPanelYGap);
    auto send = [&](int command, const std::uint8_t *params) {
      alignas(4) std::uint32_t words[2];
      int opcode = params ? gea::chips::co5300::CommandSet::qspiParameterCommand(command)
                          : gea::chips::co5300::CommandSet::qspiColorCommand(command);
      prepareCommandBuffer(opcode, 32);
      words[0] = opcode;
      if (params) std::memcpy(words + 1, params, 4);
      LcdSpiTransDescriptor desc{};
      desc.base.user = io;
      desc.base.length = params ? 64 : 32;
      desc.base.tx_buffer = words;
      desc.base.flags = params ? 0 : SPI_TRANS_CS_KEEP_ACTIVE;
      desc.flags.dc_gpio_level = io->flags.dcCmdLevel;
      return spi_device_polling_transmit(io->spiDev, &desc.base);
    };
    if (err == ESP_OK) err = send(LCD_CMD_CASET, window.columns.data());
    if (err == ESP_OK && x == 0) err = send(LCD_CMD_RASET, window.rows.data());
    if (err == ESP_OK) err = send(LCD_CMD_RAMWR, nullptr);
    if (err == ESP_OK) {
      colorStreamActive_ = true;
      err = queueColorStreamData(pixels, std::size_t(w) * height * 2, false, true);
      colorStreamActive_ = false;
    }
    return err;
  }

  esp_err_t Panel::setWindow(int x0, int y0, int x1, int y1) {
    const auto window = gea::chips::co5300::CommandSet::addressWindow(x0 + kPanelXGap - gea::chips::co5300::kPanelXGap, y0 + kPanelYGap - gea::chips::co5300::kPanelYGap, x1 + kPanelXGap - gea::chips::co5300::kPanelXGap, y1 + kPanelYGap - gea::chips::co5300::kPanelYGap);
    ESP_RETURN_ON_ERROR(txParam(LCD_CMD_CASET, window.columns.data(), window.columns.size()), kTag,
                        "send CASET failed");
    ESP_RETURN_ON_ERROR(txParam(LCD_CMD_RASET, window.rows.data(), window.rows.size()), kTag,
                        "send RASET failed");
#if GEA_EMBEDDED_COMPARISON_BENCHMARK
    gea::platform::comparison::upload::window(x0, y0, x1, y1);
#endif
    return ESP_OK;
  }

  esp_err_t Panel::txColor(int command, const void* color, std::size_t colorSize) {
    if (!panelIo_) {
      return ESP_ERR_INVALID_STATE;
    }
    const int lcdCommand = gea::chips::co5300::CommandSet::qspiColorCommand(command);
    const auto err =
        esp_lcd_panel_io_tx_color(panelIoHandle(panelIo_), lcdCommand, color, colorSize);
#if GEA_EMBEDDED_COMPARISON_BENCHMARK
    if (err == ESP_OK) {
      if (command == LCD_CMD_RAMWR) {
        gea::platform::comparison::upload::restart();
      }
      gea::platform::comparison::upload::submitted(color, colorSize);
    } else {
      gea::platform::comparison::upload::failed();
    }
#endif
    return err;
  }

  esp_err_t Panel::beginColorStream(int command) {
    if (!panelIo_ || colorStreamActive_) {
      return ESP_ERR_INVALID_STATE;
    }

    auto* io = spiPanelIo(panelIo_);
    ESP_RETURN_ON_ERROR(spi_device_acquire_bus(io->spiDev, portMAX_DELAY), kTag,
                        "acquire SPI bus failed");

    esp_err_t ret = drainInflight(io);
    if (ret != ESP_OK) {
      spi_device_release_bus(io->spiDev);
      return ret;
    }

    auto* lcdTrans = transDescriptorAt(io, 0);
    std::memset(lcdTrans, 0, sizeof(LcdSpiTransDescriptor));

    int lcdCommand = gea::chips::co5300::CommandSet::qspiColorCommand(command);
    prepareCommandBuffer(lcdCommand, io->lcdCmdBits);
    lcdTrans->base.user = io;
    lcdTrans->flags.dc_gpio_level = io->flags.dcCmdLevel;
    lcdTrans->base.length = io->lcdCmdBits;
    lcdTrans->base.tx_buffer = &lcdCommand;
    lcdTrans->base.flags |= SPI_TRANS_CS_KEEP_ACTIVE;
    if (io->flags.octalMode) {
      lcdTrans->base.flags |=
          SPI_TRANS_MULTILINE_CMD | SPI_TRANS_MULTILINE_ADDR | SPI_TRANS_MODE_OCT;
    }

    ret = spi_device_polling_transmit(io->spiDev, &lcdTrans->base);
    if (ret != ESP_OK) {
      spi_device_release_bus(io->spiDev);
      return ret;
    }

    colorStreamActive_ = true;
#if GEA_EMBEDDED_COMPARISON_BENCHMARK
    if (command == LCD_CMD_RAMWR) {
      gea::platform::comparison::upload::restart();
    }
#endif
    return ESP_OK;
  }

  esp_err_t Panel::queueColorStreamData(const void* color, std::size_t colorSize,
                                        bool keepCsActiveAfter, bool signalCompletion) {
    if (!panelIo_ || !colorStreamActive_)
      return ESP_ERR_INVALID_STATE;
    if (!color || colorSize == 0)
      return ESP_ERR_INVALID_ARG;

    auto *io = spiPanelIo(panelIo_);
    const auto *bytes = static_cast<const std::uint8_t *>(color);
    std::size_t remaining = colorSize;

    while (remaining > 0)
    {
      std::size_t chunkSize = remaining;
      if (chunkSize > io->spiTransMaxBytes)
        chunkSize = io->spiTransMaxBytes;
      const bool isLastChunk = chunkSize == remaining;

      esp_err_t ret = ESP_OK;
      auto *lcdTrans = nextQueuedDescriptor(io, ret);
      if (ret != ESP_OK)
        return ret;
      if (!lcdTrans)
        return ESP_ERR_INVALID_STATE;
      std::memset(lcdTrans, 0, sizeof(LcdSpiTransDescriptor));

      lcdTrans->base.user = io;
      lcdTrans->flags.dc_gpio_level = io->flags.dcDataLevel;
      lcdTrans->flags.en_trans_done_cb = signalCompletion && isLastChunk;
      lcdTrans->base.length = chunkSize * 8;
      lcdTrans->base.tx_buffer = bytes;
#if defined(SPI_TRANS_DMA_USE_PSRAM) && GEA_EMBEDDED_DISPLAY_DIRECT_PSRAM_FLUSH
      // A PSRAM framebuffer goes to the panel as it is (esp_lcd's
      // psram_dma_direct): without the flag the SPI driver bounces every
      // chunk through an internal-RAM copy it allocates, which fails once
      // Wi-Fi and Bluetooth hold that RAM.
      if (esp_ptr_external_ram(bytes))
        lcdTrans->base.flags |= SPI_TRANS_DMA_USE_PSRAM;
#endif
#if GEA_EMBEDDED_CO5300_SPI_MANUAL_DMA_ALIGN_FLAG
      if (esp_ptr_external_ram(bytes))
      {
        static bool warnedExternalDmaCapability = false;
        if (!warnedExternalDmaCapability)
        {
          ESP_LOGW(kTag,
                   "external LCD DMA source: ptr=%p len=%zu dma_capable=%d",
                   bytes,
                   chunkSize,
                   esp_ptr_dma_capable(bytes) ? 1 : 0);
          warnedExternalDmaCapability = true;
        }
        const auto address = reinterpret_cast<std::uintptr_t>(bytes);
        constexpr std::size_t kDmaAlignBytes = GEA_EMBEDDED_CO5300_SPI_DMA_ALIGN_BYTES;
        if (((address | chunkSize) & (kDmaAlignBytes - 1)) != 0)
        {
          ESP_LOGE(kTag,
                   "external LCD DMA chunk is not %zu-byte aligned: ptr=%p len=%zu",
                   kDmaAlignBytes,
                   bytes,
                   chunkSize);
          return ESP_ERR_INVALID_ARG;
        }
        // External PSRAM color buffers are already cache-synced by the display
        // backend. Force the SPI driver to reject, rather than silently bounce,
        // any external transaction that no longer satisfies DMA alignment.
        lcdTrans->base.flags |= SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL;
      }
#endif
      if (!isLastChunk || keepCsActiveAfter)
        lcdTrans->base.flags |= SPI_TRANS_CS_KEEP_ACTIVE;
      if (io->flags.octalMode)
      {
        lcdTrans->base.flags |= SPI_TRANS_MULTILINE_CMD | SPI_TRANS_MULTILINE_ADDR | SPI_TRANS_MODE_OCT;
      }
      else if (io->flags.quadMode)
      {
        lcdTrans->base.flags |= SPI_TRANS_MODE_QIO;
      }

      ret = spi_device_queue_trans(io->spiDev, &lcdTrans->base, portMAX_DELAY);
      if (ret != ESP_OK) {
#if GEA_EMBEDDED_COMPARISON_BENCHMARK
        gea::platform::comparison::upload::failed();
#endif
        return ret;
      }
      io->numTransInflight++;
#if GEA_EMBEDDED_COMPARISON_BENCHMARK
      gea::platform::comparison::upload::submitted(bytes, chunkSize);
#endif

      bytes += chunkSize;
      remaining -= chunkSize;
    }

    return ESP_OK;
  }

  void Panel::endColorStream()
  {
    if (!panelIo_ || !colorStreamActive_)
      return;
    auto *io = spiPanelIo(panelIo_);
    spi_device_release_bus(io->spiDev);
    colorStreamActive_ = false;
  }

// Autonomous (no-acquire) color-stream methods for the gea3d present. Kept in a
// separate file, #included here so it reaches the panel-IO internals above.
#include "chip_bindings/displays/co5300_async_stream.inc"

  esp_err_t Panel::txParam(int command, const void *param, std::size_t paramSize)
  {
    if (!panelIo_)
      return ESP_ERR_INVALID_STATE;
    return esp_lcd_panel_io_tx_param(panelIoHandle(panelIo_),
                                     gea::chips::co5300::CommandSet::qspiParameterCommand(command),
                                     param,
                                     paramSize);
  }

  esp_err_t Panel::setTearScanline(int line)
  {
    if (!panelIo_)
      return ESP_ERR_INVALID_STATE;
    if (line < 0)
      line = 0;
    // TEON mode 0 (TE at the programmed line) then set_tear_scanline (0x44). The
    // init already enables TE; re-asserting the mode here is idempotent and makes
    // the scanline take effect.
    const std::uint8_t teon[] = {0x00};
    ESP_RETURN_ON_ERROR(txParam(0x35, teon, sizeof(teon)), kTag, "TEON failed");
    const std::uint8_t scanline[] = {static_cast<std::uint8_t>((line >> 8) & 0xFF),
                                     static_cast<std::uint8_t>(line & 0xFF)};
    return txParam(0x44, scanline, sizeof(scanline));
  }

} // namespace gea::platform::esp32::chip_bindings::co5300

namespace gea::platform::esp32::chip_bindings::displays
{

  QspiPanel &qspiPanel()
  {
    return co5300::Panel::instance();
  }

  const char *qspiPanelDriverName()
  {
    return "CO5300";
  }

} // namespace gea::platform::esp32::chip_bindings::displays
