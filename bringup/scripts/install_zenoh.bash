#!/usr/bin/env bash
# Installs only into ~/.local/bin; no apt sources, root or hardware operations.
set -euo pipefail
version=1.10.2
case $(uname -m) in
    x86_64) target=x86_64-unknown-linux-gnu ;;
    aarch64) target=aarch64-unknown-linux-gnu ;;
    *) echo 'Arquitetura não validada: use build oficial compatível.' >&2; exit 2 ;;
esac
archive="zenoh-plugin-ros2dds-$version-$target-standalone.zip"
url="https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/$version/$archive"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
curl --fail --location --proto '=https' --tlsv1.2 "$url" -o "$tmp/$archive"
# Optional independently obtained SHA-256 can be enforced by provisioning.
if [[ -n ${CBR_ZENOH_SHA256:-} ]]; then
    printf '%s  %s\n' "$CBR_ZENOH_SHA256" "$tmp/$archive" | sha256sum -c -
fi
unzip -q "$tmp/$archive" -d "$tmp/unpacked"
binary=$(find "$tmp/unpacked" -type f -name zenoh-bridge-ros2dds -print -quit)
[[ -n $binary ]]
install -Dm755 "$binary" "$HOME/.local/bin/zenoh-bridge-ros2dds"
"$HOME/.local/bin/zenoh-bridge-ros2dds" --version
sha256sum "$tmp/$archive"
