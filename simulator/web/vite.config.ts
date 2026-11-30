import { fileURLToPath, URL } from "node:url";
import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";
import tailwindcss from "@tailwindcss/vite";

// The UI always talks to the simulator through relative /api URLs. In
// development Vite forwards them to the Python server; in normal use the
// Python server serves web/dist and the API from one port.
export default defineConfig({
  plugins: [react(), tailwindcss()],
  resolve: {
    alias: { "@": fileURLToPath(new URL("./src", import.meta.url)) },
  },
  server: {
    port: 1842,
    strictPort: true,
    proxy: {
      "/api": { target: "http://127.0.0.1:1843", changeOrigin: true },
    },
  },
  preview: { port: 1842, strictPort: true },
  build: { outDir: "dist", emptyOutDir: true, chunkSizeWarningLimit: 1200 },
});
