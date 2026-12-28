import { defineConfig } from 'vite';
import { fileURLToPath } from 'node:url';

export default defineConfig(({ mode }) => {
  const replay = fileURLToPath(new URL('./replay.html', import.meta.url));
  const flight = fileURLToPath(new URL('./flight.html', import.meta.url));
  const portfolio = mode === 'portfolio', pages = mode === 'pages';
  return {
    base: './',
    publicDir: pages ? false : 'public',
    optimizeDeps: { exclude: ['@0x62/jsbsim-wasm'] },
    build: {
      outDir: pages ? 'dist-pages' : portfolio ? 'dist-portfolio' : 'dist',
      rollupOptions: {
        input: pages ? flight : portfolio ? replay : {
          game: fileURLToPath(new URL('./index.html', import.meta.url)),
          replay,
          flight,
        },
      },
    },
  };
});
