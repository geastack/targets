#!/usr/bin/env node
// The panel is natively portrait (410x502) and the CO5300 has no usable XY-swap
// register, so an app that wants landscape uses the software path in
// targets/esp32/display.cpp. That path only engages when the orientation STATE
// agrees: TouchRuntime::transformTouchToLogical rotates controller coordinates
// from the same state, so a target that rotates the framebuffer without setting
// it renders sideways against un-rotated touch. This board's app_main used to
// skip that entirely, which made landscape unavailable here.
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const repoRoot = resolve(fileURLToPath(new URL('../../../../..', import.meta.url)))
const appMain = readFileSync(resolve(repoRoot, 'targets/esp32-s3/waveshare/touch-amoled-2.06/main/app_main.cpp'), 'utf8').replace(/\r\n/g, '\n')

assert.match(
  appMain,
  /#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY\s*\n#include "host\/display_orientation\.h"/,
  'the orientation state header must be included when software landscape is on'
)

// Anchor on runtimeOptions(): other `#if ...LANDSCAPE_PRIMARY` / `#else` blocks
// (the include guard, the audio task-priority default) precede it.
const landscapeBranch = appMain.match(/runtimeOptions\(\)[\s\S]*?#if GEA_EMBEDDED_DISPLAY_SOFTWARE_LANDSCAPE_PRIMARY([\s\S]*?)#else([\s\S]*?)#endif\s*\n\treturn options;/)
assert.ok(landscapeBranch, 'runtimeOptions should size the runtime from the orientation state under software landscape')

assert.match(
  landscapeBranch[1],
  /setSupportedOrientations\("landscape-primary"\)/,
  'landscape has to be declared to the orientation state, or display and touch disagree'
)
assert.match(landscapeBranch[1], /options\.width = OrientationState::width\(\)/)
assert.match(landscapeBranch[1], /options\.height = OrientationState::height\(\)/)

assert.match(
  landscapeBranch[2],
  /options\.width = gea::platform::display::kWidth/,
  'the portrait default must stay exactly as it was'
)
