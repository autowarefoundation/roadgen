// Installs the Pyodide wheel under Node and converts a map with it (smoke.py).
//
//     node smoke.mjs WHEEL
//
// The wheel is a wasm32 build that nothing on the build machine can import, so whether
// it loads is asked of Pyodide itself. It is installed by Pyodide's own loader, which
// refuses a wheel whose tag is for another ABI.

import fs from 'node:fs'
import path from 'node:path'
import { fileURLToPath, pathToFileURL } from 'node:url'

import { loadPyodide } from 'pyodide'

const here = path.dirname(fileURLToPath(import.meta.url))
const wheel = process.argv[2]
if (!wheel) {
  console.error('usage: node smoke.mjs WHEEL')
  process.exit(2)
}

const pyodide = await loadPyodide()
await pyodide.loadPackage(pathToFileURL(path.resolve(wheel)).href, { checkIntegrity: false })
pyodide.globals.set('WHEEL', path.basename(wheel))
await pyodide.runPythonAsync(fs.readFileSync(path.join(here, 'smoke.py'), 'utf8'))
