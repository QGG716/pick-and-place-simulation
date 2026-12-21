#!/bin/bash
# Run once from a fresh worktree. No previous task, job or permit state.
set -euo pipefail
old=${1:?source field tree}
test "$(realpath "$old")" != "$PWD"
test ! -e start-field.sh && test ! -d outputs/single_carton || exit 1
mkdir -p outputs/{workbench,single_carton,eco65_native}
for entry in .venv .venv-workbench build install assets/layout; do
  if [[ ! -e "$entry" ]]; then cp -a "$old/$entry" "$entry"; fi
done
for entry in "$old"/outputs/*; do
  if [[ -L "$entry" && ! -e "outputs/${entry##*/}" ]]; then cp -a "$entry" outputs/; fi
done
cp -an "$old"/outputs/eco65_native/. outputs/eco65_native/
cp -an "$old"/outputs/single_carton/calibration outputs/single_carton/
find "$old/outputs/workbench" -mindepth 1 -maxdepth 1 ! -name 'field-build-*' -exec cp -an -t outputs/workbench/ -- {} +
