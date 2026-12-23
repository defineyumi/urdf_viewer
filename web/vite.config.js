import { defineConfig } from 'vite';
import { readFileSync, existsSync, statSync, createReadStream, cpSync, mkdirSync } from 'fs';
import path from 'path';
import { fileURLToPath } from 'url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

// Read package.json to get version number
const packageJson = JSON.parse(readFileSync('./package.json', 'utf-8'));
const version = packageJson.version;

// Shared robot assets live next to web/ so we do not duplicate ~250MB of meshes.
const sharedRobotsDir = path.resolve(__dirname, '..', 'robots');
const builtinManifestPath = path.resolve(__dirname, 'builtin-robots.json');

const CONTENT_TYPES = {
  '.urdf': 'application/xml; charset=utf-8',
  '.xacro': 'application/xml; charset=utf-8',
  '.xml': 'application/xml; charset=utf-8',
  '.stl': 'model/stl',
  '.dae': 'model/vnd.collada+xml',
  '.obj': 'text/plain; charset=utf-8',
  '.mtl': 'text/plain; charset=utf-8',
  '.gltf': 'model/gltf+json',
  '.glb': 'model/gltf-binary',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.svg': 'image/svg+xml'
};

function sharedRobotsMiddleware() {
  return (req, res, next) => {
    const url = (req.url || '').split('?')[0];
    if (!url.startsWith('/robots/')) return next();
    let rel;
    try {
      rel = decodeURIComponent(url.slice('/robots/'.length));
    } catch {
      return next();
    }
    if (!rel || rel.includes('\0')) return next();
    const filePath = path.resolve(sharedRobotsDir, rel);
    if (!filePath.startsWith(sharedRobotsDir + path.sep)) return next();
    if (!existsSync(filePath) || !statSync(filePath).isFile()) return next();
    const ext = path.extname(filePath).toLowerCase();
    res.setHeader('Content-Type', CONTENT_TYPES[ext] || 'application/octet-stream');
    res.setHeader('Cache-Control', 'no-cache');
    createReadStream(filePath).pipe(res);
  };
}

// Vite plugin: replace version placeholder in HTML
function versionPlugin() {
  return {
    name: 'version-plugin',
    transformIndexHtml(html) {
      return html.replace(/Robot Viewer v\d+\.\d+\.\d+/g, `Robot Viewer v${version}`);
    }
  };
}

// Serve ../robots during dev/preview and optionally copy the listed robots into dist/.
// Set VITE_COPY_ROBOTS=1 before `npm run build` to produce a self-contained dist/.
function sharedRobotsPlugin() {
  return {
    name: 'shared-robots',
    configureServer(server) {
      server.middlewares.use(sharedRobotsMiddleware());
    },
    configurePreviewServer(server) {
      server.middlewares.use(sharedRobotsMiddleware());
    },
    closeBundle() {
      if (process.env.VITE_COPY_ROBOTS !== '1') return;
      if (!existsSync(builtinManifestPath)) return;
      const manifest = JSON.parse(readFileSync(builtinManifestPath, 'utf-8'));
      const outRoot = path.resolve(__dirname, 'dist', 'robots');
      mkdirSync(outRoot, { recursive: true });
      for (const item of manifest) {
        const folder = item.urdf.split('/')[0];
        const src = path.join(sharedRobotsDir, folder);
        const dst = path.join(outRoot, folder);
        if (existsSync(src)) cpSync(src, dst, { recursive: true });
      }
    }
  };
}

export default defineConfig({
  // Use relative paths, support file:// protocol and arbitrary deployment paths
  base: './',
  // Define global constants
  define: {
    '__APP_VERSION__': JSON.stringify(version)
  },
  plugins: [
    versionPlugin(),
    sharedRobotsPlugin(),
    // USD iframe headers plugin
    {
      name: 'configure-usd-iframe-headers',
      configureServer(server) {
        server.middlewares.use((req, res, next) => {
          // Set COEP/COOP headers for all USD-related pages and resources
          if (req.url?.includes('usd-iframe.html') ||
              req.url?.includes('usd-viewer/') ||
              req.url?.includes('usd.html')) {
            res.setHeader('Cross-Origin-Embedder-Policy', 'require-corp');
            res.setHeader('Cross-Origin-Opener-Policy', 'same-origin');
            res.setHeader('Cross-Origin-Resource-Policy', 'cross-origin');
          }
          next();
        });
      }
    }
  ],
  server: {
    port: 3000,
    open: process.env.VITE_OPEN === '1',
    hmr: {
      overlay: false
    },
    // SharedArrayBuffer requires these headers (for USD WASM)
    headers: {
      'Cross-Origin-Embedder-Policy': 'require-corp',
      'Cross-Origin-Opener-Policy': 'same-origin',
    },
    // Use environment variable configuration, use default values if not set
    allowedHosts: process.env.VITE_ALLOWED_HOSTS?.split(',') || [
      'viewer.robotsfan.com',
      'localhost',
      '127.0.0.1'
    ]
  },
  build: {
    outDir: 'dist',
    assetsDir: 'assets',
    // Code splitting optimization
    rollupOptions: {
      output: {
        // Manual chunking strategy
        manualChunks: {
          // Bundle Three.js separately
          'three': ['three'],
          // Bundle CodeMirror related packages
          'codemirror': [
            'codemirror',
            '@codemirror/autocomplete',
            '@codemirror/commands',
            '@codemirror/lang-xml',
            '@codemirror/search',
            '@codemirror/state',
            '@codemirror/view'
          ],
          // Bundle CodeMirror themes
          'codemirror-themes': [
            '@uiw/codemirror-theme-dracula',
            '@uiw/codemirror-theme-github',
            '@uiw/codemirror-theme-vscode'
          ],
          // Bundle d3 separately
          'd3': ['d3']
        },
        // File naming rules
        chunkFileNames: 'assets/js/[name]-[hash].js',
        entryFileNames: 'assets/js/[name]-[hash].js',
        assetFileNames: (assetInfo) => {
          const info = assetInfo.name.split('.');
          const ext = info[info.length - 1];
          if (/\.(mp4|webm|ogg|mp3|wav|flac|aac)(\?.*)?$/i.test(assetInfo.name)) {
            return `assets/media/[name]-[hash].[ext]`;
          }
          if (/\.(png|jpe?g|gif|svg|webp|avif)(\?.*)?$/i.test(assetInfo.name)) {
            return `assets/img/[name]-[hash].[ext]`;
          }
          if (/\.(woff2?|eot|ttf|otf)(\?.*)?$/i.test(assetInfo.name)) {
            return `assets/fonts/[name]-[hash].[ext]`;
          }
          return `assets/${ext}/[name]-[hash].[ext]`;
        }
      }
    },
    // Compression configuration
    minify: 'terser',
    terserOptions: {
      compress: {
        drop_console: true, // Remove console in production
        drop_debugger: true
      }
    },
    // Asset inline limit (assets smaller than 4kb are inlined as base64)
    assetsInlineLimit: 4096,
    // Enable CSS code splitting
    cssCodeSplit: true,
    // Generate source map (can be disabled in production to reduce size)
    sourcemap: false,
    // Enable gzip compressed size report
    reportCompressedSize: true,
    // Chunk size warning limit (500kb)
    chunkSizeWarningLimit: 1000
  },
  optimizeDeps: {
    exclude: ['urdf-loader'],
    force: true
  },
  esbuild: {
    target: 'es2020',
    charset: 'utf8'
  },
  clearScreen: false
});
