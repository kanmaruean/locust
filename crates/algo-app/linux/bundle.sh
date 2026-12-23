#!/bin/sh
# Build Locust for this kind of machine into target/release/bundle, as a .tar.gz with an installer.
#
# The app uses the system's GTK 3 and WebKitGTK 4.1, and needs a C library at least as new as the
# one here: build it on the oldest system it should run on.
set -eu

cd "$(dirname "$0")/../../.."
target=${CARGO_TARGET_DIR:-target}
here=crates/algo-app/linux

cargo build --release -p algo-app --bin locust-app --example icon
version=$(cargo pkgid -p algo-app | sed 's/.*[#@]//')
name="locust-app-$version-linux-$(uname -m)"
bundle="$target/release/bundle"
folder="$bundle/$name"
iconset="$bundle/icons.tmp"

rm -rf "$folder" "$iconset"
mkdir -p "$folder"
cp "$target/release/locust-app" "$here/locust-app.desktop" "$here/install.sh" LICENSE* "$folder/"

# The pictures are the ones the macOS icon is made of; 32x32@2x is 64 pixels wide.
"$target/release/examples/icon" "$iconset"
for made in 16:16x16 32:32x32 64:32x32@2x 128:128x128 256:256x256 512:512x512; do
    size=${made%%:*}
    apps="$folder/icons/hicolor/${size}x$size/apps"
    mkdir -p "$apps"
    cp "$iconset/icon_${made#*:}.png" "$apps/locust-app.png"
done
rm -rf "$iconset"

# Files belong to root, not to whoever built them.
tar -C "$bundle" --owner=0 --group=0 --numeric-owner -czf "$bundle/$name.tar.gz" "$name"
echo "Built $bundle/$name.tar.gz"
