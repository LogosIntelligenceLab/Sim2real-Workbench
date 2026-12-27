import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
export default defineConfig({
  plugins: [react()],
  server: { proxy: { '/api': 'http://127.0.0.1:8090' } },
  // Playwright serves the built UI here. Unmocked requests must stay local to the test server.
  preview: { proxy: {} },
});
