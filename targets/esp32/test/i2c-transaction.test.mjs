import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { fileURLToPath } from 'node:url'
import { join } from 'node:path'
import test from 'node:test'

// Feed the actual transfer code a four-byte FIFO to force continuations.
test('held I2C segments issue repeated START, final NACK, STOP and error recovery', () => {
  const build = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build/', import.meta.url))
  mkdirSync(build, { recursive: true })
  const binary = join(build, 'i2c-transaction')
  const driver = readFileSync(new URL('../i2c_transaction.c', import.meta.url), 'utf8')
  const source = `
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>
#include <string.h>
#define I2C_LL_GET(x) 4
#define I2C_LL_INTR_MASK 255
#define I2C_LL_MASTER_EVENT_INTR 255
#define ESP_OK 0
#define I2C_TRANS_START_COMMAND {.op_code=START}
#define I2C_TRANS_WRITE_COMMAND(x) {.op_code=WRITE,.ack_en=x}
#define I2C_TRANS_READ_COMMAND(x) {.op_code=READ,.ack_val=x}
#define PERIPH_RCC_ATOMIC()
#define i2c_ll_master_set_fractional_divider(...)
#define i2c_ll_update(...)
#define portENTER_CRITICAL(x)
#define portEXIT_CRITICAL(x)
#define pdMS_TO_TICKS(x) (x)
#define i2c_hal_set_bus_timing(...)
#define i2c_hal_master_set_scl_timeout_val(...)
#define i2c_ll_txfifo_rst(...)
#define i2c_ll_rxfifo_rst(...)
#define i2c_ll_disable_intr_mask(...)
enum { START, WRITE, READ, I2C_LL_CMD_STOP, I2C_LL_CMD_END, I2C_STATUS_TIMEOUT };
enum { I2C_LL_INTR_NACK=1, I2C_LL_INTR_TIMEOUT=2, I2C_LL_INTR_ARBITRATION=4,
       I2C_LL_INTR_END_DETECT=8, I2C_LL_INTR_MST_COMPLETE=16 };
typedef struct { int op_code, byte_num, ack_en, ack_val; } i2c_ll_hw_cmd_t;
typedef struct { struct { unsigned val; } int_raw; bool busy; } i2c_dev_t;
typedef struct { i2c_dev_t *dev; } i2c_hal_context_t;
typedef struct { i2c_hal_context_t hal; } Base;
typedef struct Bus { Base *base; bool async_trans; int *bus_lock_mux; atomic_int status; } *i2c_master_bus_handle_t;
typedef struct Device { i2c_master_bus_handle_t master_bus; int device_address; } *i2c_master_dev_handle_t;
static int locked, tx, rx, ncmd, nlog, fail, next;
static char logbuf[128];
static uint8_t fifo[4];
static i2c_ll_hw_cmd_t cmds[6];
static int64_t esp_timer_get_time(void) { static int64_t us; return ++us; }
static bool xSemaphoreTake(int *s, int ms) { if (*s) return false; return *s=1; }
static void xSemaphoreGive(int *s) { assert(*s); *s=0; }
static bool i2c_ll_is_bus_busy(i2c_dev_t *hw) { return hw->busy; }
static int i2c_master_bus_reset(i2c_master_bus_handle_t bus) { bus->base->hal.dev->busy=false; return ESP_OK; }
static void i2c_ll_clear_intr_mask(i2c_dev_t *hw, int mask) { hw->int_raw.val=0; }
static void i2c_ll_master_write_cmd_reg(i2c_dev_t *hw, i2c_ll_hw_cmd_t c, int i) {
  assert(i==ncmd && ncmd<6); cmds[ncmd++]=c;
}
static void i2c_ll_write_txfifo(i2c_dev_t *hw, const uint8_t *p, int n) {
  assert(tx+n<=4); memcpy(fifo+tx,p,n); tx+=n;
}
static void i2c_ll_get_rxfifo_cnt(i2c_dev_t *hw, uint32_t *n) { *n=rx; }
static void i2c_ll_read_rxfifo(i2c_dev_t *hw, uint8_t *p, int n) {
  assert(rx==n); rx=0; while(n--) *p++=next++;
}
static void i2c_hal_master_trans_start(i2c_hal_context_t *hal) {
  i2c_dev_t *hw=hal->dev;
  for (int i=0;i<ncmd;i++) {
    i2c_ll_hw_cmd_t c=cmds[i];
    switch(c.op_code) {
      case START: assert(fifo[0]==0xec || fifo[0]==0xed); logbuf[nlog++]=hw->busy?'R':'S'; hw->busy=true; break;
      case WRITE: assert(c.ack_en && tx==c.byte_num); tx=0; logbuf[nlog++]='W'; break;
      case READ: rx+=c.byte_num; assert(rx<=4); logbuf[nlog++]=c.ack_val?'N':'A'; break;
      case I2C_LL_CMD_END: hw->int_raw.val=I2C_LL_INTR_END_DETECT; logbuf[nlog++]='E'; break;
      case I2C_LL_CMD_STOP: hw->busy=false; hw->int_raw.val=I2C_LL_INTR_MST_COMPLETE; logbuf[nlog++]='P'; break;
    }
  }
  if (fail) { hw->int_raw.val=fail; fail=0; }
  ncmd=0;
}
${driver.slice(driver.indexOf('static bool execute('))}
int main(void) {
  i2c_dev_t hw={0};
  Base base={{&hw}};
  struct Bus storage={&base,false,&locked,0};
  i2c_master_bus_handle_t bus=&storage;
  struct Device d={bus,0x76};
  i2c_master_dev_handle_t dev=&d;
  uint8_t data[9]={0};
  assert(gea_i2c_acquire(dev));
  assert(gea_i2c_segment(dev,data,1,NULL,0,false,0));
  assert(hw.busy && !gea_i2c_acquire(dev));
  assert(gea_i2c_segment(dev,NULL,0,data,9,false,1));
  assert(gea_i2c_segment(dev,data,9,NULL,0,true,0));
  gea_i2c_release(dev,false);
  assert(!locked && !hw.busy && !strcmp(logbuf,"SWERWAEAEANERWEWEWP"));
  for (int i=0;i<9;i++) assert(data[i]==i);
  nlog=0;
  assert(gea_i2c_acquire(dev));
  assert(gea_i2c_segment(dev,data,1,data,1,true,2));
  gea_i2c_release(dev,false);
  assert(!memcmp(logbuf,"SWERWNP",7));
  nlog=0;
  assert(gea_i2c_acquire(dev));
  assert(gea_i2c_segment(dev,NULL,0,NULL,0,true,1));
  assert(fifo[0]==0xed && !memcmp(logbuf,"SWP",3));
  assert(gea_i2c_segment(dev,NULL,0,NULL,0,true,0));
  assert(fifo[0]==0xec);
  nlog=0;
  assert(gea_i2c_segment(dev,NULL,0,NULL,0,true,2));
  assert(!memcmp(logbuf,"SWERWP",6));
  nlog=0;
  assert(gea_i2c_segment(dev,data,1,data,1,true,3));
  assert(!memcmp(logbuf,"SWPSWNP",7));
  gea_i2c_release(dev,false);
  for (int error=1;error<=2;error++) {
    assert(gea_i2c_acquire(dev)); fail=error;
    assert(!gea_i2c_segment(dev,data,1,NULL,0,false,0));
    gea_i2c_release(dev,true);
    assert(!locked && !hw.busy);
  }
  assert(gea_i2c_acquire(dev));
  assert(gea_i2c_segment(dev,data,1,NULL,0,false,0));
  gea_i2c_release(dev,true);
  assert(!locked && !hw.busy && logbuf[nlog-1]=='P');
}
`
  const compile = spawnSync(process.env.CC || 'cc', ['-std=c11', '-x', 'c', '-', '-o', binary], { input: source, encoding: 'utf8' })
  assert.equal(compile.status, 0, compile.stderr)
  const run = spawnSync(binary, [], { encoding: 'utf8' })
  assert.equal(run.status, 0, run.stderr)
})

test('only the owning handle can continue a chain and an expired chain fails closed', () => {
  const build = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build/', import.meta.url))
  mkdirSync(build, { recursive: true })
  const binary = join(build, 'i2c-ownership')
  const src = readFileSync(new URL('../device_io.cpp', import.meta.url), 'utf8')
  const source = `
#include <cassert>
#include <cstdint>
#include <mutex>
#include <utility>
using i2c_master_dev_handle_t = int;
using i2c_master_bus_handle_t = int;
using esp_timer_handle_t = int;
struct esp_timer_create_args_t { void (*callback)(void *); const char *name; };
constexpr int ESP_OK=0;
static int64_t now;
static int held, releases, removed, normal;
static bool active;
static int64_t esp_timer_get_time() { return now; }
static int esp_timer_create(esp_timer_create_args_t *, int *timer) { *timer=1; return 0; }
static bool esp_timer_is_active(int) { return active; }
static int esp_timer_start_periodic(int, int) { active=true; return 0; }
static void esp_timer_stop(int) { active=false; }
static int i2c_master_bus_rm_device(int) { ++removed; return 0; }
static void i2c_del_master_bus(int) {}
static bool gea_i2c_acquire(int dev) { assert(!held); held=dev; return true; }
static void gea_i2c_release(int dev,bool) { assert(held==dev); ++releases; held=0; }
static bool gea_i2c_segment(int dev,const uint8_t *,size_t,uint8_t *,size_t,bool,int) { return dev==held; }
#define i2c_master_transmit_receive(...) (++normal,0)
#define i2c_master_transmit(...) (++normal,0)
#define i2c_master_receive(...) (++normal,0)
#define i2c_master_probe(...) (++normal,0)
namespace io {
namespace {
${src.slice(src.indexOf('struct Device {'), src.indexOf('int open('))}
${src.slice(src.indexOf('void close(int handle)'), src.indexOf('namespace {\n// An admission'))}
}
int main() {
  using namespace io;
  devices[0]={1,1}; devices[1]={2,1}; devices[2]={3,2};
  auto send=[](int id, bool stop) { return transfer(id,nullptr,0,nullptr,0,stop,0); };
  assert(send(1,false) && held==1 && active);
  assert(!send(2,true) && send(3,true) && normal==1);
  close(2);
  assert(removed==0 && held==1);
  assert(send(1,true) && removed==1 && !active && !held);
  assert(send(1,false));
  now+=200000;
  assert(send(1,false));
  now+=100000;
  expireTransactions(nullptr);
  assert(held==1);
  now+=160000;
  expireTransactions(nullptr);
  assert(!held && !active && !send(1,true) && normal==1);
  assert(send(1,true) && normal==2);
  assert(send(1,false));
  close(1);
  assert(!held && !active && releases==3 && removed==2);
}
`
  const compile = spawnSync(process.env.CXX || 'c++', ['-std=c++20', '-x', 'c++', '-', '-o', binary], { input: source, encoding: 'utf8' })
  assert.equal(compile.status, 0, compile.stderr)
  const run = spawnSync(binary, [], { encoding: 'utf8' })
  assert.equal(run.status, 0, run.stderr)
})
