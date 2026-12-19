// Writes the geatsc step's depfile: every framework source file that can move
// geatsc's output, found fresh after each geatsc run.
//
// These files used to be found once at configure time and listed as DEPENDS of
// the geatsc step. That list went stale: a file added to the framework was not
// on it until a reconfigure, and a file deleted from it made ninja refuse to
// build ("needed by ..., missing and no known rule to make it"). Ninja reloads a
// depfile after every run of the step, so a new file is tracked from the first
// build that sees it, and a deleted one only reruns geatsc. Neither reconfigures.
//
// usage: node geatsc-input-set.mts --depfile <file> --target <output>
//          --query <dir> <prunes> <exts> <names> <excluded-prefixes> [--query ...]
// Each comma-separated list may be "-" for empty. A name in <names> is matched
// whole and an <excluded-prefixes> entry is a path prefix. Directory symlinks
// are followed, as gea-find-files.mjs does by default.
import fs from 'node:fs'
import path from 'node:path'

interface Query {
  readonly dir: string
  readonly prunes: ReadonlySet<string>
  readonly exts: ReadonlySet<string>
  readonly names: ReadonlySet<string>
  readonly excluded: readonly string[]
}

interface Options {
  readonly depfile: string
  readonly target: string
  readonly queries: readonly Query[]
}

function list(value: string | undefined): string[] {
  if (value === undefined) throw new Error('geatsc-input-set: --query needs <dir> <prunes> <exts> <names> <excluded-prefixes>')
  return value === '-' ? [] : value.split(',').filter((entry) => entry !== '')
}

function parse(argv: readonly string[]): Options {
  let depfile = ''
  let target = ''
  const queries: Query[] = []
  for (let index = 0; index < argv.length; index += 1) {
    const arg = argv[index]
    if (arg === '--depfile') depfile = argv[++index] ?? ''
    else if (arg === '--target') target = argv[++index] ?? ''
    else if (arg === '--query') {
      const dir = argv[++index]
      if (dir === undefined) throw new Error('geatsc-input-set: --query needs a directory')
      queries.push({
        dir,
        prunes: new Set(list(argv[++index])),
        exts: new Set(list(argv[++index]).map((ext) => ext.toLowerCase())),
        names: new Set(list(argv[++index])),
        excluded: list(argv[++index]),
      })
    } else throw new Error(`geatsc-input-set: unexpected argument ${arg}`)
  }
  if (depfile === '' || target === '') throw new Error('geatsc-input-set: --depfile and --target are required')
  return { depfile, target, queries }
}

function find(query: Query): string[] {
  const out: string[] = []
  const visited = new Set<string>()
  const walk = (current: string): void => {
    let real: string
    try {
      real = fs.realpathSync(current)
    } catch {
      return
    }
    if (visited.has(real)) return
    visited.add(real)
    let entries: fs.Dirent[]
    try {
      entries = fs.readdirSync(current, { withFileTypes: true })
    } catch {
      return
    }
    for (const entry of entries) {
      const full = path.join(current, entry.name)
      let isDir = entry.isDirectory()
      let isFile = entry.isFile()
      if (entry.isSymbolicLink()) {
        try {
          const stat = fs.statSync(full)
          isDir = stat.isDirectory()
          isFile = stat.isFile()
        } catch {
          continue
        }
      }
      if (isDir) {
        if (!query.prunes.has(entry.name)) walk(full)
      } else if (isFile && (query.names.has(entry.name) || query.exts.has(path.extname(entry.name).toLowerCase()))) {
        const file = full.split(path.sep).join('/')
        if (!query.excluded.some((prefix) => file.startsWith(prefix))) out.push(file)
      }
    }
  }
  try {
    walk(fs.realpathSync(query.dir))
  } catch {
    // A missing directory contributes no files.
  }
  return out
}

// Make syntax: a space, '#' or '$' in a path is escaped, and each file sits on
// its own continued line.
const escape = (file: string): string => file.replace(/([ #])/g, '\\$1').replace(/\$/g, '$$$$')

const options = parse(process.argv.slice(2))
const files = [...new Set(options.queries.flatMap(find))]
const text = `${escape(options.target)}: \\\n${files.map((file) => `  ${escape(file)}`).join(' \\\n')}\n`
fs.writeFileSync(options.depfile, text)
