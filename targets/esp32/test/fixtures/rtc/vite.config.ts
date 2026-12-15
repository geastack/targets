import { resolve } from 'node:path'
import { geaPlugin } from '@geajs/vite-plugin'

export default {
  root: import.meta.dirname,
  plugins: [geaPlugin()],
  build: { rollupOptions: { input: resolve(import.meta.dirname, 'index.ts') } }
}
