#!/usr/bin/env bash
# Print guide.html to ../Pindad-UGV-UAV-system-guide.pdf with headless Chrome (A4; the page footer comes from the CSS).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
chrome="$(command -v google-chrome || command -v chromium || command -v chromium-browser || true)"
[ -n "$chrome" ] || { echo "Needs google-chrome or chromium." >&2; exit 1; }
out="$here/../Pindad-UGV-UAV-system-guide.pdf"
profile="$(mktemp -d)"
trap 'rm -rf "$profile"' EXIT

"$chrome" --headless=new --disable-gpu --user-data-dir="$profile" --no-pdf-header-footer \
    --print-to-pdf="$out" "file://$here/guide.html" > /dev/null 2>&1
echo "$out"
