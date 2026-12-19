#!/usr/bin/env sh
# Стартување на симулаторот на роботската рака (Linux / macOS)
cd "$(dirname "$0")" || exit 1
if ! command -v node >/dev/null 2>&1; then
  echo "Node.js не е инсталиран. Преземете го LTS од https://nodejs.org"
  exit 1
fi
if [ ! -d node_modules ]; then
  echo "Инсталирање на зависностите (првиот пат)..."
  npm install || exit 1
fi
exec node server/server.js --open
