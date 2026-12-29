import { execFileSync } from 'node:child_process'
import { readdirSync } from 'node:fs'
import { homedir } from 'node:os'
import { join, resolve } from 'node:path'

const source = resolve('scripts/concat.cpp')
const include = '-I' + resolve(process.env.GEA_COMPILER_RUNTIME)
const toolRoot = join(process.env.IDF_TOOLS_PATH || join(homedir(), '.espressif'), 'tools/riscv32-esp-elf')
// readdirSync spells Windows paths with backslashes, and the driver there is an .exe.
const compiler = readdirSync(toolRoot, { recursive: true })
  .filter((file) => /[\\/]bin[\\/]riscv32-esp-elf-g\+\+(\.exe)?$/.test(file))
  .sort()
  .at(-1)
if (!compiler) throw new Error(`Missing Mosaico GCC toolchain in ${toolRoot}`)
execFileSync(
  join(toolRoot, compiler),
  [
    '-std=c++20',
    '-O2',
    '-Werror=array-bounds',
    '-Werror=stringop-overflow',
    include,
    '-c',
    source,
    '-o',
    join(process.env.GEA_TEST_BUILD_DIR, 'string-concatenation-riscv.o')
  ],
  { stdio: 'inherit' }
)
console.log('RISC-V GCC optimized string concatenation: passed')
