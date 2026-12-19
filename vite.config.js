// Vite конфигурација (развој преку server/server.js или самостојно „npx vite“)
import { defineConfig } from 'vite';

export default defineConfig({
  base: '/',
  publicDir: 'public',
  build: {
    outDir: 'dist',
    chunkSizeWarningLimit: 1200,
  },
  server: { port: 5173 },
});
