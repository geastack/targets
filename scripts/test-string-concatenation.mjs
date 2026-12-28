import { execFileSync } from 'node:child_process'
import { readdirSync } from 'node:fs'
import { homedir } from 'node:os'
import { join, resolve } from 'node:path'

const root = resolve(process.env.GEASTACK_ROOT, 'compiler')
const source = join(root, 'test/runtime/string-concatenation.cpp')
const include = `-I${join(root, 'src/targets/cpp/runtime')}`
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
    '-DGEA_CONCAT_COMPILE_ONLY=1',
    include,
    '-c',
    source,
    '-o',
    join(root, 'measurements/string-concatenation-riscv.o')
  ],
  { stdio: 'inherit' }
)
console.log('RISC-V GCC optimized string concatenation: passed')
