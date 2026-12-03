#!/bin/bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
if [[ -n "$(git status --porcelain)" ]]; then
  git add -A
  if ! git diff --cached --quiet; then
    git commit -m "Update MickeyDuck shared files $(date '+%Y-%m-%d %H:%M')"
  fi
fi
if ! git pull --rebase; then
  if [[ -d "$(git rev-parse --git-path rebase-merge)" || -d "$(git rev-parse --git-path rebase-apply)" ]]; then
    git rebase --abort
  fi
  echo "Sync stopped. Your local commit is saved; resolve the GitHub changes before retrying."
  exit 1
fi
git push
echo "MickeyDuck share is synced with GitHub."
