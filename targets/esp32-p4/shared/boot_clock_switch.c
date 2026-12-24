// IDF 6.0.2 recalibrates the CPU PLL early in every app start, and runs the CPU
// and its buses from the 40 MHz crystal meanwhile. The PSRAM keeps its 200 MHz
// clock, so a cache line written back in that window underflows the PSRAM
// controller's FIFO and reaches the memory corrupted. ESP-IDF fixed this after
// 6.0.3 (commit edd9adc71 on release/v6.0) by slowing the PSRAM down around the
// switch; this does the same. On an IDF that has the fix it changes nothing.
#include "sdkconfig.h"

// Frequency scaling and light sleep restore the clock from IDF's own table,
// which has no 320 MHz.
#if GEA_P4_CPU_MHZ && (GEA_P4_CPU_MHZ != 320 || !CONFIG_ESP32P4_SELECTS_REV_LESS_V3 || !CONFIG_SPIRAM || CONFIG_PM_ENABLE)
#error "GEA_P4_CPU_MHZ supports only 320, on revision 1 silicon with PSRAM, without CONFIG_PM_ENABLE"
#endif

#if CONFIG_SPIRAM
#include <stdbool.h>

#include "esp_attr.h"
#include "esp_private/mspi_timing_tuning.h"
#include "soc/rtc.h"

#if GEA_P4_CPU_MHZ
#include "esp_private/regi2c_ctrl.h"
#include "esp_rom_regi2c.h"
#include "esp_rom_sys.h"
#include "hal/clk_tree_ll.h"
#include "hal/regi2c_ctrl_ll.h"
#include "soc/regi2c_cpll.h"
// For a board whose core supply is too low for 360 MHz (cpuFreq in its
// definition). IDF has no 320 MHz entry: the PLL runs at 40 MHz x 8.
static void IRAM_ATTR setCpuPll320(void)
{
	clk_ll_cpu_set_src(SOC_CPU_CLK_SRC_XTAL);
	clk_ll_bus_update();
	ANALOG_CLOCK_ENABLE();
	regi2c_ctrl_ll_cpll_calibration_start();
	esp_rom_regi2c_write(I2C_CPLL, I2C_CPLL_HOSTID, I2C_CPLL_OC_DIV_7_0, 8);
	while (!regi2c_ctrl_ll_cpll_calibration_is_done()) {}
	esp_rom_delay_us(20);
	regi2c_ctrl_ll_cpll_calibration_stop();
	ANALOG_CLOCK_DISABLE();
	clk_ll_cpu_set_src(SOC_CPU_CLK_SRC_CPLL);
	clk_ll_bus_update();
	esp_rom_set_cpu_ticks_per_us(320);
}
#endif

void __real_rtc_clk_cpu_freq_set_config(const rtc_cpu_freq_config_t *config);

void IRAM_ATTR __wrap_rtc_clk_cpu_freq_set_config(const rtc_cpu_freq_config_t *config)
{
	// The first call is the one in esp_clk_init(), before the scheduler and the
	// other core run. The early speed helpers are only safe there.
	static DRAM_ATTR bool booted;
	const bool atBoot = !booted;
	booted = true;
	if (atBoot) mspi_timing_enter_low_speed_early();
	__real_rtc_clk_cpu_freq_set_config(config);
#if GEA_P4_CPU_MHZ
	if (atBoot) setCpuPll320();
#endif
	if (atBoot) mspi_timing_enter_high_speed_early();
}
#endif
