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
// usage: node geatsc-input-set.mjs --depfile <file> --target <output>
//          --query <dir> <prunes> <exts> <names> <excluded-prefixes> [--query ...]
//        [--query-dirs-file <file> <prunes> <exts> <names>]
// --query-dirs-file runs one query per directory listed in <file>, one per
// line: the app's sources outside its own folder, which the geatsc step writes
// (gea-source-dirs.txt) before this script runs. A missing file adds nothing.
// Each comma-separated list may be "-" for empty. A name in <names> is matched
// whole and an <excluded-prefixes> entry is a path prefix. Directory symlinks
// are followed, as gea-find-files.mjs does by default.
import fs from 'node:fs'
import path from 'node:path'

function list(value) {
  if (value === undefined) throw new Error('geatsc-input-set: --query needs <dir> <prunes> <exts> <names> <excluded-prefixes>')
  return value === '-' ? [] : value.split(',').filter((entry) => entry !== '')
}

function parse(argv) {
  let depfile = ''
  let target = ''
  const queries = []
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
    } else if (arg === '--query-dirs-file') {
      const file = argv[++index]
      if (file === undefined) throw new Error('geatsc-input-set: --query-dirs-file needs a file')
      const prunes = new Set(list(argv[++index]))
      const exts = new Set(list(argv[++index]).map((ext) => ext.toLowerCase()))
      const names = new Set(list(argv[++index]))
      let dirs = []
      try {
        dirs = fs.readFileSync(file, 'utf8').split('\n').map((line) => line.trim()).filter(Boolean)
      } catch {
        // No list: the app imports nothing from outside its folder.
      }
      for (const dir of dirs) queries.push({ dir, prunes, exts, names, excluded: [] })
    } else throw new Error(`geatsc-input-set: unexpected argument ${arg}`)
  }
  if (depfile === '' || target === '') throw new Error('geatsc-input-set: --depfile and --target are required')
  return { depfile, target, queries }
}

function find(query) {
  const out = []
  const visited = new Set()
  const walk = (current) => {
    let real
    try {
      real = fs.realpathSync(current)
    } catch {
      return
    }
    if (visited.has(real)) return
    visited.add(real)
    let entries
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
const escape = (file) => file.replace(/([ #])/g, '\\$1').replace(/\$/g, '$$$$')

const options = parse(process.argv.slice(2))
const files = [...new Set(options.queries.flatMap(find))]
const text = `${escape(options.target)}: \\\n${files.map((file) => `  ${escape(file)}`).join(' \\\n')}\n`
fs.writeFileSync(options.depfile, text)
