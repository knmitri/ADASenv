import { defineConfig } from '@playwright/test';
export default defineConfig({
  testDir: './e2e', timeout: 65_000, workers: 1,
  use: { baseURL: process.env.ADAS_WORKBENCH_URL || 'http://127.0.0.1:8000',
    channel: process.env.ADAS_BROWSER_CHANNEL || undefined,
    launchOptions: { args: ['--enable-webgl', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] } },
});