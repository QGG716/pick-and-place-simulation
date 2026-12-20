#!/usr/bin/env bash
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
root=${1:?offline replay root required}
here=docs/evidence/20261220_layered_r5
mkdir -p "$root/viewer"
capture() {
    name=$1
    shift
    timeout 120 xvfb-run -a -s '-screen 0 1640x1080x24' bash "$here/view.sh" "$root" "$@" --capture "$root/viewer/$name.png"
    test -s "$root/viewer/$name.png"
}
capture direct --sequence 同层衔接 --case e324c69d-0-chain-0 --at-release
capture gate --sequence 同层衔接 --case e324c69d-0-chain-0-next
capture withdraw --sequence 同层衔接 --case 6264ddda-0-chain-1 --at-release
capture fallback --sequence 同层衔接 --case 6264ddda-0-chain-0 --at-release
capture deferred --case 06e49d08-0 --at-release
capture failure --case 17d0fe97-3
capture reobserve --case 02c15f23-0
capture refresh --sequence 同层衔接 --case b3107332-1-chain-2 --at-release
capture retained --sequence 同层衔接 --case b3107332-1-chain-0-next
