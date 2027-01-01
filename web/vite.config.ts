import { defineConfig } from "vitest/config";
import react from "@vitejs/plugin-react";

export default defineConfig({
  base: process.env.VITE_BASE_PATH ?? "./",
  plugins: [react()],
  worker: {
    format: "es",
  },
  resolve: {
    preserveSymlinks: true,
  },
  server: {
    port: 5173,
    proxy: {
      "/api": {
        target: "http://127.0.0.1:8000",
        changeOrigin: true,
      },
      "/ws": {
        target: "ws://127.0.0.1:8000",
        ws: true,
      },
    },
  },
  build: {
    outDir: "dist",
    sourcemap: false,
    chunkSizeWarningLimit: 1200,
  },
  test: {
    coverage: {
      provider: "v8",
      include: [
        "src/protocol/**/*.ts",
        "src/replay/**/*.ts",
        "src/store/**/*.ts",
        "src/scene3d/geo3d.ts",
      ],
      exclude: ["**/*.test.ts"],
      thresholds: {
        lines: 85,
        branches: 80,
      },
    },
  },
});
