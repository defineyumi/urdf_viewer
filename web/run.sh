#!/usr/bin/env bash
# Start the web engineering viewer locally (Vite dev server).
# Usage:
#   ./run.sh                 # dev server on http://127.0.0.1:3000
#   ./run.sh --open          # also open the browser
#   ./run.sh build           # production build into web/dist
#   ./run.sh preview         # preview the production build
set -euo pipefail

cd "$(dirname "$0")"

if [ ! -d node_modules ]; then
    echo "[run.sh] Installing npm dependencies..."
    npm install --no-audit --no-fund
fi

mode="${1:-dev}"
shift || true

case "$mode" in
    dev)
        if [ "${1:-}" = "--open" ] || [ "${OPEN:-0}" = "1" ]; then
            VITE_OPEN=1 npm run dev -- "$@"
        else
            npm run dev -- "$@"
        fi
        ;;
    build)
        npm run build
        ;;
    preview)
        npm run preview
        ;;
    test)
        npm test
        ;;
    *)
        echo "Usage: $0 [dev|build|preview|test] [--open]" >&2
        exit 1
        ;;
esac
