import { defineConfig } from '@playwright/test';

const baseURL = 'http://127.0.0.1:18090';
export default defineConfig({
  testDir: './tests',
  workers: 1,
  use: {
    baseURL,
    locale: 'zh-CN',
    viewport: { width:1280, height:960 },
    launchOptions: { executablePath: process.env.PLAYWRIGHT_CHROMIUM_EXECUTABLE_PATH },
  },
  webServer: process.env.SIM2REAL_TEST_WORKBENCH_SIM === '1' ? undefined : {
    command: 'npm run preview -- --port 18090 --strictPort',
    url: baseURL,
    reuseExistingServer: false,
  },
  reporter: 'list',
});
