#!/bin/sh
# Fetch the parts of asimovinc/asimov-1 (formerly menloresearch/asimov-1) this project reads, at a pinned commit, into
# external/asimov-1: README.md, electrical/ and sim-model/ (text files; no 3D shapes).
# The mechanical CAD (~23 MB) is skipped. Pass MESHES=1 to also fetch the sim-model STL meshes
# (~118 MB; phase 6 needs them).
#
# Uses GitHub's tree API and raw.githubusercontent.com, not git, so it needs no git config.
#
#   sh scripts/fetch-asimov-1.sh [COMMIT]
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
SHA=${1:-8706ae89295b99c15a0d1a02eb2e5c9e77090718}
dest=$here/external/asimov-1
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

# GITHUB_TOKEN, when set (CI), lifts the API's limit for anonymous callers (60 an hour, per address)
if [ -n "${GITHUB_TOKEN:-}" ]; then set -- -H "Authorization: Bearer $GITHUB_TOKEN"; else set --; fi
# -L: the API answers a moved repository with a 301 (menloresearch/ moved to asimovinc/ in December 2026)
curl -sSfL --retry 3 "$@" "https://api.github.com/repos/asimovinc/asimov-1/git/trees/$SHA?recursive=1" -o "$tmp/tree.json"
MESHES=${MESHES:-0} python3 -I - "$tmp/tree.json" > "$tmp/files.txt" <<'EOF'
import json, os, sys
t = json.load(open(sys.argv[1]))
assert not t["truncated"]
meshes = os.environ["MESHES"] == "1"
for e in t["tree"]:
    p = e["path"]
    if e["type"] != "blob" or e.get("size", 0) == 0:
        continue
    if not (p.startswith(("electrical/", "sim-model/")) or p == "README.md"):
        continue
    if p.endswith((".wrl", ".step")):
        continue
    if p.lower().endswith(".stl") and not meshes:
        continue
    print(p)
EOF

mkdir -p "$dest"
n=0
while read -r p; do
    if [ ! -s "$dest/$p" ]; then
        mkdir -p "$dest/$(dirname "$p")"
        curl -sSfL --retry 3 "https://raw.githubusercontent.com/asimovinc/asimov-1/$SHA/$p" -o "$dest/$p"
    fi
    n=$((n + 1))
done < "$tmp/files.txt"
echo "$SHA" > "$dest/TREE_SHA"
echo "asimov-1 @ $SHA: $n files in $dest"
