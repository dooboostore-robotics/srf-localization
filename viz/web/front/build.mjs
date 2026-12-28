// index.ts and all that it imports → artifacts/viz/web/srf_localization.js, one file: node build.mjs (pnpm build)
import * as esbuild from 'esbuild';
import { srfViz } from '../../../../srf-viz/src/web/front/esbuild_plugin.mjs';  // SWC, srf-viz/i18n, srf-viz/util … stay outside: the viewer serves them once for all

await esbuild.build({
  absWorkingDir: import.meta.dirname,
  entryPoints: { srf_localization: 'index.ts' },
  outdir: '../../../artifacts/viz/web',
  bundle: true, format: 'esm', target: 'es2022', charset: 'utf8', legalComments: 'none', minify: true,
  plugins: [srfViz],
}).catch(() => process.exit(1));  // esbuild has said why, and the file stays as it was
