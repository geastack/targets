import assert from 'node:assert/strict'
import { spawnSync } from 'node:child_process'
import { existsSync, mkdirSync } from 'node:fs'
import { dirname, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

// Builds the storage service with ESP-IDF's own NVS sources and runs it on the
// host, with and without NVS encryption.
const here = dirname(fileURLToPath(import.meta.url))
const root = resolve(here, '../../../..')
const core = resolve(process.env.GEA_CORE_DIR || resolve(root, 'core/packages/core'))
const host = resolve(process.env.GEA_HOST_DIR || resolve(root, 'core/packages/host'))
const nvs = process.env.IDF_PATH && resolve(process.env.IDF_PATH, 'components/nvs_flash')
if (!nvs || !existsSync(resolve(nvs, 'src/nvs_api.cpp'))) {
  process.stdout.write('Storage service test skipped: provide IDF_PATH\n')
  process.exit(0)
}
const output = resolve(process.env.GEA_TEST_OUTPUT || resolve(process.cwd(), 'build'))
mkdirSync(output, { recursive: true })
const compiler = process.env.CXX || (process.platform === 'win32' ? 'clang++' : 'c++')
const compile = (...args) => {
  const compiled = spawnSync(compiler, args, { encoding: 'utf8' })
  assert.equal(compiled.status, 0, compiled.error?.message ?? compiled.stderr)
}

const fixture = resolve(here, 'storage-service-fixture')
const nvsSources = ['nvs_api', 'nvs_cxx_api', 'nvs_encrypted_partition', 'nvs_handle_locked', 'nvs_handle_simple',
  'nvs_item_hash_list', 'nvs_page', 'nvs_pagemanager', 'nvs_partition', 'nvs_partition_lookup',
  'nvs_partition_manager', 'nvs_platform', 'nvs_storage', 'nvs_types']
for (const encryption of [0, 1]) {
  const flags = ['-std=gnu++23', '-O1', '-g', '-fsanitize=address,undefined', '-UNDEBUG',
    '-DESP_PLATFORM=1', `-DGEA_TEST_ENCRYPTION=${encryption}`, '-include', resolve(fixture, 'newlib.h'),
    '-I', fixture, '-I', resolve(here, '..'), '-I', resolve(here, '../services'),
    ...[resolve(core, 'include'), resolve(host, 'include'), resolve(nvs, 'include'), resolve(nvs, 'private_include'),
      resolve(nvs, 'src'), resolve(nvs, '../esp_common/include')].flatMap(path => ['-isystem', path])]
  const objects = nvsSources.map(name => {
    const object = resolve(output, `storage-service-test-${encryption}-${name}.o`)
    compile(...flags, '-w', '-c', resolve(nvs, 'src', `${name}.cpp`), '-o', object)
    return object
  })
  const binary = resolve(output, `storage-service-test-${encryption}${process.platform === 'win32' ? '.exe' : ''}`)
  compile(...flags, '-Wall', '-Wextra', '-Werror', resolve(here, 'storage-service.cpp'),
    resolve(here, '../services/storage_service.cpp'), ...objects, '-o', binary)
  const run = spawnSync(binary, [], { encoding: 'utf8' })
  assert.equal(run.status, 0, run.error?.message ?? run.stderr)
  process.stdout.write(run.stdout)
}
