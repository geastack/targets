// services/memmove.cpp against a byte-by-byte reference, for every overlap:
// the answer is always memmove's, and the slow routine runs only when one
// range starts inside the other.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import { dirname, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'
const here = dirname(fileURLToPath(import.meta.url))
const output = resolve(process.env.GEA_TEST_OUTPUT || resolve(process.cwd(), 'build'))
mkdirSync(output, { recursive: true })
const binary = resolve(output, `memmove-test${process.platform === 'win32' ? '.exe' : ''}`)
const source = readFileSync(resolve(here, '../services/memmove.cpp'), 'utf8').replace('#include "esp_attr.h"', '#define IRAM_ATTR')
const main = `
#include <cstdio>
#include <vector>
static int slow = 0;
void *__real_memmove(void *to, const void *from, std::size_t count) {
  slow++;
  std::vector<char> kept(static_cast<const char *>(from), static_cast<const char *>(from) + count);
  for (std::size_t i = 0; i < count; i++) static_cast<char *>(to)[i] = kept[i];
  return to;
}
int main() {
  constexpr int size = 160;
  int checked = 0;
  for (int count = 0; count <= 40; count++)
    for (int from = 40; from < 80; from++)
      for (int to = 0; to < 120; to++) {
        char now[size], want[size];
        for (int i = 0; i < size; i++) now[i] = want[i] = static_cast<char>(i * 7 + 1);
        for (int i = 0; i < count; i++) want[to + i] = static_cast<char>((from + i) * 7 + 1);
        const bool meet = count > 0 && to < from + count && from < to + count;
        const int before = slow;
        if (__wrap_memmove(now + to, now + from, count) != now + to) return 1;
        if (std::memcmp(now, want, size) != 0) return 2;
        if ((slow != before) != meet) return 3;
        checked++;
      }
  std::printf("memmove: %d copies agree\\n", checked);
}
`
const compiled = spawnSync(process.env.CXX || (process.platform === 'win32' ? 'clang++' : 'c++'), ['-std=c++20', '-O1', '-g',
  '-fsanitize=address,undefined', '-Wall', '-Wextra', '-Werror', '-x', 'c++', '-', '-o', binary], { encoding: 'utf8', input: source + main })
assert.equal(compiled.status, 0, compiled.stderr)
const run = spawnSync(binary, [], { encoding: 'utf8' })
assert.equal(run.status, 0, `exit ${run.status}: ${run.stderr}`)
process.stdout.write(run.stdout)
