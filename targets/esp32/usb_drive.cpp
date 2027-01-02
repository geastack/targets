// UsbDrive: the microSD card as a mass-storage drive on the chip's high-speed USB
// device port. That port has pads and a transceiver of its own, apart from the
// console port used for flashing (USB Serial/JTAG or UART), so both can
// run at once. Card, descriptors and endpoint sizes follow VIEWE's DesKnob code
// (viewe_desknob 0.1.2, bsp_usb.c).
#include "platform/usb_drive.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"
#if CONFIG_IDF_TARGET_ESP32S31
#include "soc/hp_alive_sys_reg.h"
#endif
#include "soc/soc.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_msc.h"

namespace gea::platform::storage {
// sdcard_mount.cpp
bool lendSdCard(sdmmc_card_t &card);
void takeSdCardBack(const sdmmc_card_t &card);
}  // namespace gea::platform::storage

namespace {
constexpr char kTag[] = "usb_drive";
constexpr int kConfigurationLength = TUD_CONFIG_DESC_LEN + TUD_MSC_DESC_LEN;

const tusb_desc_device_t kDevice = {
	.bLength = sizeof(tusb_desc_device_t),
	.bDescriptorType = TUSB_DESC_DEVICE,
	.bcdUSB = 0x0200,
	.bDeviceClass = TUSB_CLASS_MISC,
	.bDeviceSubClass = MISC_SUBCLASS_COMMON,
	.bDeviceProtocol = MISC_PROTOCOL_IAD,
	.bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
	.idVendor = 0x303A,
	.idProduct = 0x4002,
	.bcdDevice = 0x0100,
	.iManufacturer = 1,
	.iProduct = 2,
	.iSerialNumber = 3,
	.bNumConfigurations = 1,
};
const tusb_desc_device_qualifier_t kQualifier = {
	.bLength = sizeof(tusb_desc_device_qualifier_t),
	.bDescriptorType = TUSB_DESC_DEVICE_QUALIFIER,
	.bcdUSB = 0x0200,
	.bDeviceClass = TUSB_CLASS_MISC,
	.bDeviceSubClass = MISC_SUBCLASS_COMMON,
	.bDeviceProtocol = MISC_PROTOCOL_IAD,
	.bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
	.bNumConfigurations = 1,
	.bReserved = 0,
};
const std::uint8_t kFullSpeed[] = {
	TUD_CONFIG_DESCRIPTOR(1, 1, 0, kConfigurationLength, TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),
	TUD_MSC_DESCRIPTOR(0, 4, 0x01, 0x81, 64),
};
const std::uint8_t kHighSpeed[] = {
	TUD_CONFIG_DESCRIPTOR(1, 1, 0, kConfigurationLength, TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),
	TUD_MSC_DESCRIPTOR(0, 4, 0x01, 0x81, 512),
};
const char kEnglish[] = {0x09, 0x04, 0};
// The chip's own address: a computer tells two boards apart by it.
char serial[13];
const char *strings[] = {kEnglish, "Geastack", "SD card", serial, "SD card"};

sdmmc_card_t card;
tinyusb_msc_storage_handle_t storage = nullptr;
bool running = false;

// Held by the USB task while it reads or writes the card, so that the card is
// never taken away in the middle.
std::mutex cardLock;

void deleteStorage()
{
	std::lock_guard<std::mutex> lock(cardLock);
	tinyusb_msc_delete_storage(storage);
	storage = nullptr;
}
}  // namespace

// The library answers a write before the card has the data, and only logs a
// failure: the computer would take a lost block for a saved one. Write first,
// then answer.
extern "C" int32_t __wrap_tud_msc_write10_cb(uint8_t, uint32_t sector, uint32_t offset, uint8_t *bytes, uint32_t size)
{
	const std::uint32_t sectorSize = card.csd.sector_size;
	std::lock_guard<std::mutex> lock(cardLock);
	if (!storage || offset || size % sectorSize) return TUD_MSC_RET_ERROR;
	if (sdmmc_write_sectors(&card, bytes, sector, size / sectorSize) != ESP_OK) return TUD_MSC_RET_ERROR;
	return static_cast<int32_t>(size);
}

extern "C" int32_t __real_tud_msc_read10_cb(uint8_t lun, uint32_t sector, uint32_t offset, void *bytes, uint32_t size);
extern "C" int32_t __wrap_tud_msc_read10_cb(uint8_t lun, uint32_t sector, uint32_t offset, void *bytes, uint32_t size)
{
	std::lock_guard<std::mutex> lock(cardLock);
	if (!storage) return TUD_MSC_RET_ERROR;
	return __real_tud_msc_read10_cb(lun, sector, offset, bytes, size);
}

// The disk's name on the computer. The library's own says "TEST MSC Storage".
extern "C" uint32_t tud_msc_inquiry2_cb(uint8_t, scsi_inquiry_resp_t *disk, uint32_t)
{
	std::memcpy(disk->vendor_id, "Geastack", sizeof(disk->vendor_id));
	std::memcpy(disk->product_id, "SD card         ", sizeof(disk->product_id));
	std::memcpy(disk->product_rev, "1.0 ", sizeof(disk->product_rev));
	return sizeof(*disk);
}

#if CONFIG_IDF_TARGET_ESP32S31
// IDF hands the transceiver's PLL and suspend to the USB controller. On this chip
// that leaves it asleep after a power-on, and nothing enumerates unless the ROM
// downloader ran first and forced it awake. Force it awake the way the ROM does.
extern "C" void __real__usb_utmi_hal_init(void *hal);
extern "C" void __wrap__usb_utmi_hal_init(void *hal)
{
	__real__usb_utmi_hal_init(hal);
	REG_SET_BIT(HP_ALIVE_SYS_USB_OTGHS_CTRL_REG,
		HP_ALIVE_SYS_REG_USB_OTGHS_PHY_PLL_EN | HP_ALIVE_SYS_REG_USB_OTGHS_PHY_SUSPENDM);
	REG_SET_BIT(HP_ALIVE_SYS_USB_OTGHS_CTRL_REG,
		HP_ALIVE_SYS_REG_USB_OTGHS_PHY_PLL_FORCE_EN | HP_ALIVE_SYS_REG_USB_OTGHS_PHY_SUSPENDM_FORCE_EN);
	esp_rom_delay_us(1000);  // PLL lock before the controller's core reset
}

#endif

extern "C" bool gea_usb_drive_start()
{
	if (running) return true;
	if (!gea::platform::storage::lendSdCard(card)) return false;

	std::uint8_t mac[6] = {};
	esp_efuse_mac_get_default(mac);
	std::snprintf(serial, sizeof(serial), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

	// The card stays the computer's across a replug; only stop() takes it back.
	tinyusb_msc_driver_config_t driver = {};
	driver.user_flags.auto_mount_off = 1;
	esp_err_t err = tinyusb_msc_install_driver(&driver);
	if (err == ESP_OK) {
		tinyusb_msc_storage_config_t config = {};
		config.mount_point = TINYUSB_MSC_STORAGE_MOUNT_USB;
		config.medium.card = &card;
		config.fat_fs.do_not_format = true;
		config.fat_fs.config.max_files = 4;
		config.fat_fs.config.allocation_unit_size = 16 * 1024;
		err = tinyusb_msc_new_storage_sdmmc(&config, &storage);
		if (err == ESP_OK) {
			tinyusb_config_t usb = TINYUSB_DEFAULT_CONFIG();
			usb.descriptor.device = &kDevice;
			usb.descriptor.full_speed_config = kFullSpeed;
			usb.descriptor.high_speed_config = kHighSpeed;
			usb.descriptor.qualifier = &kQualifier;
			usb.descriptor.string = strings;
			usb.descriptor.string_count = sizeof(strings) / sizeof(strings[0]);
			err = tinyusb_driver_install(&usb);
			if (err != ESP_OK) deleteStorage();
		}
		if (err != ESP_OK) tinyusb_msc_uninstall_driver();
	}
	if (err != ESP_OK) {
		ESP_LOGE(kTag, "not started: %s", esp_err_to_name(err));
		gea::platform::storage::takeSdCardBack(card);
		return false;
	}
	running = true;
	ESP_LOGI(kTag, "sharing the card, %llu MB",
		static_cast<unsigned long long>(card.csd.capacity) * card.csd.sector_size / 1000000);
	return true;
}

extern "C" void gea_usb_drive_stop()
{
	if (!running) return;
	tud_disconnect();
	deleteStorage();
	tinyusb_driver_uninstall();
	tinyusb_msc_uninstall_driver();
#if CONFIG_IDF_TARGET_ESP32S31
	REG_CLR_BIT(HP_ALIVE_SYS_USB_OTGHS_CTRL_REG,
		HP_ALIVE_SYS_REG_USB_OTGHS_PHY_PLL_FORCE_EN | HP_ALIVE_SYS_REG_USB_OTGHS_PHY_SUSPENDM_FORCE_EN);
#endif
	gea::platform::storage::takeSdCardBack(card);
	running = false;
	ESP_LOGI(kTag, "the app has the card back");
}

extern "C" bool gea_usb_drive_running() { return running; }

// A pulled plug shows as a suspended bus: the board runs on, and has no line
// that tells it the cable's power is gone.
extern "C" bool gea_usb_drive_connected() { return running && tud_mounted() && !tud_suspended(); }
