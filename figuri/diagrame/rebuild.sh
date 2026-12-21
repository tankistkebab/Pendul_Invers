#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
cd "$REPO_DIR"
for f in figuri/diagrame/src/diag_*.tex; do
    pdflatex -interaction=nonstopmode -output-directory=figuri/diagrame "$f" > /dev/null
done
pdflatex -interaction=nonstopmode -output-directory=figuri/diagrame figuri/diagrame/src/anexa_listari.tex > /dev/null
rm -f figuri/diagrame/*.aux figuri/diagrame/*.log figuri/diagrame/*.toc
echo "Rebuilt all diagrams and code listings PDF in figuri/diagrame/"
