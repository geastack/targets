// Runs ESP-IDF's linker-script generator (tools/ldgen/ldgen.py) only when its
// result can change.
//
// IDF reruns ldgen whenever any library of the executable changes, which after
// a one-file edit is every build: ~4 s spent re-parsing 41 unchanged .lf
// fragment files with pyparsing and running objdump over 155 libraries one
// after another (IDF 6.0.2 lists 76 of them twice, as idf::x and __idf_x).
// ldgen reads only object and section NAMES from those dumps, never sizes or
// offsets, so a library whose names did not change cannot change the script.
//
// This keeps, per library, a hash of those names, refreshed by one objdump
// (~0.06 s) only when the archive changed, and keys the result on them plus
// every other ldgen input: the template, the fragments, sdkconfig, the root
// Kconfig, the env file and ldgen's own source. A matching key reuses the
// stored script; otherwise the real ldgen runs, on a de-duplicated library
// list (ldgen stores archives by file name, so a repeat only overwrites
// itself), and its output is stored.
//
// ESP-IDF runs every Python step through its PYTHON build property; the target
// points it at a one-line launcher (python-ldgen-shim.sh.in, or .cmd.in on
// Windows) that only starts this script with the real interpreter first. So
// the routing below is the same on every OS: ldgen goes through the cache,
// any other Python step runs unchanged, stdio and exit code included.
//
// usage: node ldgen-cache.mts <python> [python arguments...]
import { spawn } from 'node:child_process'
import { createHash } from 'node:crypto'
import fs from 'node:fs'
import path from 'node:path'

interface LibraryEntry {
  readonly size: number
  readonly mtimeMs: number
  readonly ino: number
  readonly names: string
}

interface Result {
  readonly code: number
  readonly stdout: string
}

function run(command: string, args: readonly string[], capture: boolean): Promise<Result> {
  return new Promise((resolve, reject) => {
    const child = spawn(command, args, {
      env: { ...process.env, LC_ALL: 'C' },
      stdio: capture ? ['ignore', 'pipe', 'inherit'] : 'inherit',
    })
    const chunks: Buffer[] = []
    child.stdout?.on('data', (chunk: Buffer) => chunks.push(chunk))
    child.on('error', reject)
    child.on('close', (code) => resolve({ code: code ?? 1, stdout: Buffer.concat(chunks).toString('utf8') }))
  })
}

async function inParallel<T, R>(items: readonly T[], limit: number, work: (item: T) => Promise<R>): Promise<R[]> {
  const results: R[] = new Array<R>(items.length)
  let next = 0
  const worker = async (): Promise<void> => {
    while (next < items.length) {
      const index = next++
      results[index] = await work(items[index] as T)
    }
  }
  await Promise.all(Array.from({ length: Math.min(limit, items.length) }, worker))
  return results
}

// The names ldgen parses out of `objdump -h`: each object's header line and
// each section name, in order.
function sectionNames(dump: string): string {
  const hash = createHash('sha256')
  for (const line of dump.split('\n')) {
    if (/^\S.*:\s+file format /.test(line)) hash.update(`O ${line.slice(0, line.indexOf(':'))}\n`)
    else {
      const section = /^\s*\d+\s+(\.\S+)/.exec(line)
      if (section) hash.update(`S ${section[1]}\n`)
    }
  }
  return hash.digest('hex')
}

function fileHash(hash: ReturnType<typeof createHash>, label: string, file: string): void {
  hash.update(`\0${label}\0${file}\0`)
  try {
    hash.update(fs.readFileSync(file))
  } catch {
    hash.update('\0missing\0')
  }
}

const [python = '', ...pythonArgs] = process.argv.slice(2)
if (python === '') throw new Error('usage: ldgen-cache.mts <python> [python arguments...]')
const ldgen = pythonArgs[0] ?? ''
const args = pythonArgs.slice(1)
const passThrough = (): Promise<number> => run(python, pythonArgs, false).then((result) => result.code)
const isLdgen = ldgen.replace(/\\/g, '/').endsWith('/tools/ldgen/ldgen.py')
// Set once the real ldgen has been started, so a failure after that is not
// answered by running it a second time.
let ldgenStarted = false

async function main(): Promise<number> {
  const options = new Map<string, string>()
  for (let index = 0; index < args.length; index += 1) {
    const arg = args[index] as string
    // --check-mapping is the only option without a value; a run that asks for
    // the mapping check is left to ldgen alone.
    if (arg === '--check-mapping' || !arg.startsWith('--')) {
      ldgenStarted = true
      return passThrough()
    }
    options.set(arg, args[++index] ?? '')
  }
  const output = options.get('--output')
  const librariesFile = options.get('--libraries-file')
  const objdump = options.get('--objdump')
  if (!output || !librariesFile || !objdump) {
    ldgenStarted = true
    return passThrough()
  }

  const cacheDir = path.join(path.dirname(librariesFile), 'ldgen-cache')
  fs.mkdirSync(cacheDir, { recursive: true })
  const indexFile = path.join(cacheDir, 'libraries.json')
  const keyFile = path.join(cacheDir, 'key')
  const storedOutput = path.join(cacheDir, 'output.ld')

  const libraries = fs.readFileSync(librariesFile, 'utf8').split('\n').map((line) => line.trim()).filter((line) => line !== '')
  const unique = [...new Set(libraries)]

  let known: Record<string, LibraryEntry> = {}
  try {
    known = JSON.parse(fs.readFileSync(indexFile, 'utf8')) as Record<string, LibraryEntry>
  } catch {
    known = {}
  }
  const entries = await inParallel(unique, 8, async (library): Promise<[string, LibraryEntry]> => {
    const stat = fs.statSync(library)
    const previous = known[library]
    if (previous && previous.size === stat.size && previous.mtimeMs === stat.mtimeMs && previous.ino === stat.ino) return [library, previous]
    const dump = await run(objdump, ['-h', library], true)
    if (dump.code !== 0) throw new Error(`${objdump} -h ${library} failed (${dump.code})`)
    return [library, { size: stat.size, mtimeMs: stat.mtimeMs, ino: stat.ino, names: sectionNames(dump.stdout) }]
  })
  const index: Record<string, LibraryEntry> = Object.fromEntries(entries)
  fs.writeFileSync(indexFile, JSON.stringify(index))

  const hash = createHash('sha256')
  hash.update(`${python}\0${ldgen}\0`)
  for (const [option, value] of options) if (option !== '--output' && option !== '--libraries-file') hash.update(`${option}=${value}\0`)
  for (const library of unique) hash.update(`${path.basename(library)}\0${index[library]?.names ?? ''}\0`)
  for (const option of ['--input', '--config', '--kconfig', '--env-file']) {
    const file = options.get(option)
    if (file) fileHash(hash, option, file)
  }
  for (const fragment of (options.get('--fragments-list') ?? '').split(';').filter((entry) => entry !== '')) fileHash(hash, 'fragment', fragment)
  const ldgenDir = path.dirname(ldgen)
  fileHash(hash, 'ldgen', ldgen)
  for (const source of fs.readdirSync(path.join(ldgenDir, 'ldgen')).filter((name) => name.endsWith('.py')).sort()) {
    fileHash(hash, 'ldgen-module', path.join(ldgenDir, 'ldgen', source))
  }
  const key = hash.digest('hex')

  if (fs.existsSync(storedOutput) && fs.existsSync(keyFile) && fs.readFileSync(keyFile, 'utf8') === key) {
    const script = fs.readFileSync(storedOutput)
    if (!fs.existsSync(output) || !fs.readFileSync(output).equals(script)) fs.writeFileSync(output, script)
    // ninja must see the output as newer than the library that triggered the
    // step, or it reruns the step (and relinks) on every following build.
    const now = new Date()
    fs.utimesSync(output, now, now)
    return 0
  }

  fs.rmSync(keyFile, { force: true })
  const deduplicated = path.join(cacheDir, 'libraries')
  fs.writeFileSync(deduplicated, unique.join('\n') + '\n')
  const ldgenArgs = args.slice()
  ldgenArgs[ldgenArgs.indexOf('--libraries-file') + 1] = deduplicated
  ldgenStarted = true
  const result = await run(python, [ldgen, ...ldgenArgs], false)
  if (result.code !== 0) return result.code
  fs.copyFileSync(output, storedOutput)
  fs.writeFileSync(keyFile, key)
  return 0
}

// A failure of the cache itself never fails the build: ldgen runs as it would
// without it.
;(isLdgen ? main() : ((ldgenStarted = true), passThrough()))
  .catch(async (error: unknown) => {
    process.stderr.write(`ldgen-cache: ${error instanceof Error ? error.message : String(error)}\n`)
    return ldgenStarted ? 1 : passThrough()
  })
  .then((code) => process.exit(code))
