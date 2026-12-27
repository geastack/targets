// Exercise the flash worker's actual write loop with deterministic short
// writes, positional writes and errors, without a flash device.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'

const source = readFileSync(new URL('../geapp/geapp_flash_vfs.c', import.meta.url), 'utf8')
const program = `
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <sys/types.h>
#include <stdint.h>
typedef struct { int fd; const void *in; size_t size; off_t offset; long result; } Call;
static unsigned char app[2050923];
static size_t progress, sinceIdle, delays, calls, failAt, shortAt;
static bool positional;
static void vTaskDelay(int ticks) {
  assert(ticks == 1 && sinceIdle == 32768);
  ++delays;
  sinceIdle = 0;
}
static ssize_t transfer(const void *src, size_t n) {
  assert(src == app + progress && sinceIdle + n <= 32768);
  ++calls;
  if (calls == failAt) {errno=ENOSPC; return -1;}
  if (calls == shortAt) n/=2;
  progress+=n;
  sinceIdle+=n;
  return n;
}
static ssize_t write(int fd, const void *src, size_t n) {
  assert(fd==4 && !positional);
  return transfer(src,n);
}
static ssize_t pwrite(int fd, const void *src, size_t n, off_t off) {
  assert(fd==4 && positional && off==17+progress);
  return transfer(src,n);
}
${source.slice(source.indexOf('#define WRITE_QUANTUM'),source.indexOf('static void doLseek'))}
${source.match(/static void doPwrite.*/)[0]}
int main(void) {
  Call c={.fd=4,.in=app,.size=sizeof app,.offset=17};
  doWrite(&c);
  assert(c.result==sizeof app && delays==62);
  positional=true;
  progress=0;
  doPwrite(&c);
  assert(c.result==sizeof app && delays==125);
  positional=false;
  progress=0;
  c.size=0;
  doWrite(&c);
  assert(c.result==0);
  c.size=sizeof app;
  failAt=calls+1;
  doWrite(&c);
  assert(c.result==-1 && errno==ENOSPC);
  failAt=calls+2;
  doWrite(&c);
  assert(c.result>0 && c.result==progress && errno==ENOSPC);
  progress=0;
  shortAt=calls+1;
  doWrite(&c);
  assert(c.result==16384 && calls==shortAt);
  for(int i=0;i<8;i++){
    c.in=app+progress;
    c.size=4096;
    doWrite(&c);
    assert(c.result==4096);
  }
  assert(sinceIdle==16384);
}`
const dir = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build', import.meta.url))
mkdirSync(dir, { recursive: true })
const exe = join(dir, 'geapp-flash-write')
const build = spawnSync(process.env.CC || 'cc', ['-x', 'c', '-std=c11', '-o', exe, '-'], { input: program, encoding: 'utf8' })
assert.equal(build.status, 0, build.stderr)
const test = spawnSync(exe, [], { encoding: 'utf8' })
assert.equal(test.status, 0, test.stderr)
console.log('PASS flash write scheduling, offsets, short writes and errors')
