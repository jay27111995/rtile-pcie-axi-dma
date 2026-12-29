#!/bin/bash
# WaveDrom JSON -> SVG (WaveDrom CLI through npx, needs Node.js)
set -e
cd "$(dirname "$0")"
for j in *.json; do
    case "$j" in *.cfg.json) continue ;; esac
    npx -y wavedrom-cli@3 -i "$j" -s "${j%.json}.svg"
    echo "wrote ${j%.json}.svg"
done
