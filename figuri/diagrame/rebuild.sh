#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
for f in src/*.tex; do
    pdflatex -interaction=nonstopmode -output-directory=. "$f" > /dev/null
done
rm -f *.aux *.log
echo "Rebuilt all diagrams in $(pwd)"
