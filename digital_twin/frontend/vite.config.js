import { defineConfig } from 'vite';

// En desarrollo el backend corre en :8000 y Vite en :5173. El proxy hace que
// /api, /healthz, /ws y /models funcionen igual que en producción (mismo origen),
// así main.js no necesita ninguna URL hardcodeada.
export default defineConfig({
    server: {
        host: true,
        port: 5173,
        proxy: {
            '/api': 'http://127.0.0.1:8000',
            '/healthz': 'http://127.0.0.1:8000',
            '/ws': {
                target: 'ws://127.0.0.1:8000',
                ws: true
            }
        }
    },
    build: {
        outDir: 'dist',
        emptyOutDir: true,
        sourcemap: false
    }
});
