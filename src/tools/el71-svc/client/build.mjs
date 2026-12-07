// Bundles the codegen output of the el71 service into `dist/service.js`.
//
// Run from the api-daemon checkout (`services/el71/client/`), where
// build.rs wrote `generated/el71_service.js`. The bundle exposes the
// `lib_el71` global and expects the `ExternalAPI` global, which
// applications load from http://127.0.0.1/api/v1/shared/core.js (like every
// other service client).
import { build } from 'esbuild'
import { mkdirSync } from 'node:fs'

const entry = process.env.EL71_CLIENT_ENTRY ?? 'generated/el71_service.js'
const outfile = process.env.EL71_CLIENT_OUT ?? 'dist/service.js'

mkdirSync(outfile.replace(/\/[^/]*$/, ''), { recursive: true })

await build({
  entryPoints: [entry],
  bundle: true,
  format: 'iife',
  globalName: 'lib_el71',
  target: ['firefox84'],
  outfile,
  legalComments: 'none',
  logLevel: 'info',
})
