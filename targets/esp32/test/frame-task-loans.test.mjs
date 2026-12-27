// services/frame_task_loans.h: tasks that ask while frames go by, that give up
// when none does, and that give back more than one block between two frames.
import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync } from 'node:fs'
import { dirname, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'
const here = dirname(fileURLToPath(import.meta.url))
const output = resolve(process.env.GEA_TEST_OUTPUT || resolve(process.cwd(), 'build'))
mkdirSync(output, { recursive: true })
const binary = resolve(output, `frame-task-loans-test${process.platform === 'win32' ? '.exe' : ''}`)
const main = `
#include "frame_task_loans.h"
#include <cstdio>
#include <cstdlib>
#include <set>
#include <thread>
#include <vector>
using namespace std::chrono_literals;
int main() {
  gea::platform::esp32::services::FrameTaskLoans<4> loans;
  // Only the frame task touches these.
  std::set<void *> out;
  int lent = 0, refused = 0;
  const auto lend = [&](std::size_t bytes) -> void * {
    if (out.size() == 4) { refused++; return nullptr; }
    void *block = std::malloc(bytes);
    out.insert(block);
    lent++;
    return block;
  };
  const auto takeBack = [&](void *block) {
    if (out.erase(block) != 1) std::abort();
    std::free(block);
  };
  // No frame comes: the wish is withdrawn, and a later frame must not grant it.
  if (loans.ask(64, 20ms)) return 1;
  loans.serve(lend, takeBack);
  if (lent != 0) return 2;

  std::atomic<int> busy{3};
  std::vector<std::thread> tasks;
  for (int n = 0; n < 3; n++)
    tasks.emplace_back([&, n] {
      for (int turn = 0; turn < 300; turn++) {
        void *a = loans.ask(32 + n, 5s);
        void *b = loans.ask(48 + n, 5s);
        if (a) static_cast<char *>(a)[31 + n] = 1;
        if (b) static_cast<char *>(b)[47 + n] = 1;
        if (a && !loans.giveBack(a)) std::abort();
        if (b && !loans.giveBack(b)) std::abort();
      }
      busy--;
    });
  while (busy > 0) { loans.serve(lend, takeBack); std::this_thread::yield(); }
  for (std::thread &task : tasks) task.join();
  loans.serve(lend, takeBack);
  if (!out.empty()) return 3;
  if (lent + refused != 1800) return 4;

  int blocks[5];
  for (int n = 0; n < 5; n++)
    if (loans.giveBack(blocks + n) != (n < 4)) return 5;
  int back = 0;
  loans.serve(lend, [&](void *) { back++; });
  if (back != 4) return 6;
  std::printf("frame task loans: 1800 wishes answered\\n");
}
`
for (const sanitizer of ['address,undefined', 'thread']) {
  const compiled = spawnSync(process.env.CXX || (process.platform === 'win32' ? 'clang++' : 'c++'), ['-std=c++20', '-O1', '-g',
    `-fsanitize=${sanitizer}`, '-Wall', '-Wextra', '-Werror', '-I', resolve(here, '../services'), '-x', 'c++', '-', '-o', binary],
  { encoding: 'utf8', input: main })
  assert.equal(compiled.status, 0, compiled.stderr)
  // GCC's ThreadSanitizer refuses to start when the kernel maps the program
  // where it keeps its shadow memory, which recent Linux kernels do most of the
  // time. Without address randomisation the layout is the one it expects.
  const fixedLayout = sanitizer === 'thread' && process.platform === 'linux'
  const run = fixedLayout
    ? spawnSync('setarch', ['-R', binary], { encoding: 'utf8' })
    : spawnSync(binary, [], { encoding: 'utf8' })
  assert.equal(run.status, 0, `exit ${run.status}: ${run.stderr}`)
  process.stdout.write(run.stdout)
}
