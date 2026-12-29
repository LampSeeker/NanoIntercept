import { defineConfig } from 'vite';
import { fileURLToPath } from 'node:url';

export default defineConfig(({ mode }) => {
  const replay = fileURLToPath(new URL('./replay.html', import.meta.url));
  const portfolio = mode === 'portfolio';
  return {
    base: './',
    publicDir: 'public',
    build: {
      outDir: portfolio ? 'dist-portfolio' : 'dist',
      rollupOptions: {
        input: replay,
      },
    },
  };
});
