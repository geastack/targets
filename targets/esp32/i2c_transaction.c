// SPDX-License-Identifier: Apache-2.0
// IDF's public transaction entry points release bus_lock_mux after each
// transfer and reset a busy controller on entry. For a held transaction use
// the same hardware END that the driver uses between FIFO chunks. Poll raw
// events with the driver's master IRQs masked until STOP releases the bus.
#include "i2c_transaction.h"
#include "esp_timer.h"
#include "i2c_private.h"

int gea_i2c_port(i2c_master_bus_handle_t bus)
{
    return bus->base->port_num;
}

static bool execute(i2c_hal_context_t *hal, int index, bool stop, int64_t deadline)
{
    i2c_dev_t *hw = hal->dev;
    if (esp_timer_get_time() >= deadline) return false;
    i2c_ll_hw_cmd_t last = { .op_code = stop ? I2C_LL_CMD_STOP : I2C_LL_CMD_END };
    i2c_ll_master_write_cmd_reg(hw, last, index);
    i2c_ll_clear_intr_mask(hw, I2C_LL_INTR_MASK);
    i2c_hal_master_trans_start(hal);
    const uint32_t complete = stop ? I2C_LL_INTR_MST_COMPLETE : I2C_LL_INTR_END_DETECT;
    do {
        uint32_t events = hw->int_raw.val;
        if (events & (I2C_LL_INTR_NACK | I2C_LL_INTR_TIMEOUT | I2C_LL_INTR_ARBITRATION)) return false;
        if (events & complete) return true;
    } while (esp_timer_get_time() < deadline);
    return false;
}

bool gea_i2c_acquire(i2c_master_dev_handle_t dev)
{
    i2c_master_bus_handle_t bus = dev->master_bus;
    if (bus->async_trans || !xSemaphoreTake(bus->bus_lock_mux, pdMS_TO_TICKS(250))) return false;
    i2c_hal_context_t *hal = &bus->base->hal;
    if (i2c_ll_is_bus_busy(hal->dev)) {
        xSemaphoreGive(bus->bus_lock_mux);
        return false;
    }
#if CONFIG_PM_ENABLE
    if (bus->base->pm_lock && esp_pm_lock_acquire(bus->base->pm_lock) != ESP_OK) {
        xSemaphoreGive(bus->bus_lock_mux);
        return false;
    }
#endif
    portENTER_CRITICAL(&bus->base->spinlock);
    i2c_ll_disable_intr_mask(hal->dev, I2C_LL_MASTER_EVENT_INTR);
    PERIPH_RCC_ATOMIC() {
        i2c_hal_set_bus_timing(hal, dev->scl_speed_hz, bus->base->clk_src, bus->base->clk_src_freq_hz);
    }
    i2c_hal_master_set_scl_timeout_val(hal, dev->scl_wait_us, bus->base->clk_src_freq_hz);
    i2c_ll_master_set_fractional_divider(hal->dev, 0, 0);
    i2c_ll_update(hal->dev);
    i2c_ll_txfifo_rst(hal->dev);
    i2c_ll_rxfifo_rst(hal->dev);
    portEXIT_CRITICAL(&bus->base->spinlock);
    return true;
}

void gea_i2c_release(i2c_master_dev_handle_t dev, bool aborting)
{
    i2c_master_bus_handle_t bus = dev->master_bus;
    i2c_hal_context_t *hal = &bus->base->hal;
    if (aborting && i2c_ll_is_bus_busy(hal->dev) && !(hal->dev->int_raw.val & I2C_LL_INTR_ARBITRATION)) {
        if (!execute(hal, 0, true, esp_timer_get_time() + 2000)) {
            // Some controllers need a full peripheral reset to clear a
            // stuck STOP. Let IDF restore the target-specific timing.
            if (i2c_master_bus_reset(bus) != ESP_OK) atomic_store(&bus->status, I2C_STATUS_TIMEOUT);
        }
    }
    i2c_ll_clear_intr_mask(hal->dev, I2C_LL_INTR_MASK);
#if CONFIG_PM_ENABLE
    if (bus->base->pm_lock) esp_pm_lock_release(bus->base->pm_lock);
#endif
    xSemaphoreGive(bus->bus_lock_mux);
}

static bool phase(i2c_master_dev_handle_t dev, const uint8_t *tx, uint8_t *rx,
                  size_t length, bool read, bool stop, int64_t deadline)
{
    i2c_hal_context_t *hal = &dev->master_bus->base->hal;
    i2c_dev_t *hw = hal->dev;
    bool first = true;
    do {
        int cmd = 0;
        const unsigned addressBytes = first ? 1 : 0;
        const size_t limit = I2C_LL_GET(FIFO_LEN) - addressBytes;
        const size_t count = length < limit ? length : limit;
        if (first) {
            i2c_ll_hw_cmd_t start = I2C_TRANS_START_COMMAND;
            i2c_ll_master_write_cmd_reg(hw, start, cmd++);
            uint8_t address = (dev->device_address << 1) | read;
            i2c_ll_write_txfifo(hw, &address, 1);
            first = false;
        }
        if (!read || addressBytes) {
            i2c_ll_hw_cmd_t write = I2C_TRANS_WRITE_COMMAND(true);
            write.byte_num = addressBytes + (read ? 0 : count);
            if (!read && count) {
                i2c_ll_write_txfifo(hw, tx, count);
                tx += count;
            }
            i2c_ll_master_write_cmd_reg(hw, write, cmd++);
        }
        length -= count;
        if (read && count) {
            // NACK only the last byte of a read, including before a restart.
            i2c_ll_hw_cmd_t ack = I2C_TRANS_READ_COMMAND(0);
            ack.byte_num = count - (length == 0);
            if (ack.byte_num) i2c_ll_master_write_cmd_reg(hw, ack, cmd++);
            if (!length) {
                i2c_ll_hw_cmd_t nack = I2C_TRANS_READ_COMMAND(1);
                nack.byte_num = 1;
                i2c_ll_master_write_cmd_reg(hw, nack, cmd++);
            }
        }
        if (!execute(hal, cmd, stop && !length, deadline)) return false;
        if (read && count) {
            uint32_t ready;
            i2c_ll_get_rxfifo_cnt(hw, &ready);
            if (ready != count) return false;
            i2c_ll_read_rxfifo(hw, rx, count);
            rx += count;
        }
    } while (length);
    return true;
}

bool gea_i2c_segment(i2c_master_dev_handle_t dev, const uint8_t *tx, size_t n,
                     uint8_t *rx, size_t m, bool stop, int operation)
{
    const int64_t deadline = esp_timer_get_time() + 250000;
    // 0 = write, 1 = read, 2 = write/restart/read, 3 = write/STOP/read.
    // Keep the IDF semaphore through both phases even with an intermediate STOP.
    if (operation == 1) return phase(dev, NULL, rx, m, true, stop, deadline);
    if (!phase(dev, tx, NULL, n, false, operation == 3 || (operation == 0 && stop), deadline)) return false;
    return operation == 0 || phase(dev, NULL, rx, m, true, true, deadline);
}
