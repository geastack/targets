import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { mkdirSync, readFileSync } from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'

const build = process.env.GEA_TEST_BUILD_DIR || fileURLToPath(new URL('../../../build/', import.meta.url))
mkdirSync(build, { recursive: true })
const binary = path.join(build, 'mosaico-preview-test' + (process.platform === 'win32' ? '.exe' : ''))
const source = readFileSync(new URL('../../esp32-s31/espressif/mosaico/camera.cpp', import.meta.url), 'utf8')
const scaler = source.match(/static void scaleOnCpu\([\s\S]*?\n}/)?.[0]
assert.ok(scaler)
const crop = source.match(/const int cw = [\s\S]*?const int top = .*?;/)?.[0]
const sample = source.match(/const int sx = left [\s\S]*?const int sy = top .*?;/)?.[0]
assert.ok(crop && sample)
const advance = source.match(/if \(!written \|\| now - nextFrame[^;]*;\s*nextFrame \+= period;/)?.[0]
assert.ok(advance)
const input = `
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <vector>
namespace pixel { using native_t = uint16_t; }
${source.match(/struct Preview \{[\s\S]*?\n};/)[0]}
${scaler}
int main() {
  // The actual sensor supplies one frame every 64 ms. The JPEG clock must
  // recover from a brief stall without emitting any sensor frame twice.
  const int period = 1000000 / 15;
  for (int delay : {0, 40000, 63000}) {
    int written=0, nextFrame=0;
    for (int i=0; i<250; i++) {
      const int now = delay + i * 64000 + (i == 100 ? 51000 : 0);
      if (now + period / 2 < nextFrame) continue;
      ${advance}
      written++;
    }
    assert(written==240);
  }
  // Three nested regions exercise the sensor coordinates used at each zoom.
  struct { int width, height; } source{640,480};
  for (int zoom : {100,200,300}) {
    ${crop}
    const int w=160, h=120;
    for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
      ${sample}
      assert(sx>=0 && sx<640 && sy>=0 && sy<480);
      const int region = sx<160 || sx>=480 || sy<120 || sy>=360 ? 1 :
                         sx<214 || sx>=426 || sy<160 || sy>=320 ? 2 : 3;
      assert(region >= zoom/100);
      if (x==0 && y==0) assert(region == zoom/100);
      if (x==80 && y==60) assert(region == 3);
    }
  }
  source = {1280,720};
  for (int zoom : {100,200,300}) {
    ${crop}
    assert(2*left+cw==1280 && 2*top+ch==720);
    assert(cw==(zoom==100?1280:zoom==200?640:424));
    assert(ch==72000/zoom);
  }
  Preview wide{{},320,180};
  for (int i=1;i<=320*180;++i) wide.pixels.push_back(i);
  std::vector<uint16_t> screen(480*480);
  scaleOnCpu(wide,screen.data(),480,480,1,false);
  for (int y=0;y<480;++y) for (int x=0;x<480;++x)
    assert(screen[y*480+x] == (y<105 || y>=375 ? 0 : 1+((y-105)*2/3)*320+x*2/3));
  Preview frame{{},160,120};
  for (int i=1; i<=160*120; ++i) frame.pixels.push_back(i);
  for (bool mirror : {false,true}) {
    std::vector<uint16_t> out(480*480);
    for (int fit : {0,1,2}) {
      scaleOnCpu(frame,out.data(),480,480,fit,mirror);
      for (int y=0;y<480;++y) for (int x=0;x<480;++x) {
        const int sx = fit==1 ? x/3 : fit==0 ? 20+x/4 : x/3;
        const int sy = fit==1 ? (y-60)/3 : y/4;
        const bool blank = fit==1 && (y<60 || y>=420);
        assert(out[y*480+x] == (blank ? 0 : 1+sy*160+(mirror ? 159-sx : sx)));
      }
    }
    scaleOnCpu(frame,out.data(),316,236,1,mirror);
    for (int y=0;y<236;++y) {
      assert(!out[316*y]);
      assert(out[316*y+1] && out[316*y+315]);
    }
    scaleOnCpu(frame,out.data(),160,120,2,mirror);
    assert(out.front()==(mirror ? 160 : 1));
    assert(out[19199]==(mirror ? 19041 : 19200));
  }
}
`
const result = spawnSync(process.env.CXX || (process.platform === 'win32' ? 'clang++' : 'c++'),
  ['-std=c++20', '-O2', '-x', 'c++', '-', '-o', binary], { input, encoding: 'utf8', env: { ...process.env, TMPDIR: build } })
assert.equal(result.status, 0, result.stderr)
const test = spawnSync(binary, [], { encoding: 'utf8' })
assert.equal(test.status, 0, test.stderr)
console.log('Mosaico camera: zoom, full frame, centered crop, fractional fit, stretch and mirroring passed')
