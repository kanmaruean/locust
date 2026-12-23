#!/bin/sh
# Build Locust.app into target/release/bundle.
#
# It is signed for this Mac only. To give it to others, sign it again with a Developer ID and
# have Apple notarize it, or their Macs refuse to open it.
set -eu

cd "$(dirname "$0")/../../.."
target=${CARGO_TARGET_DIR:-target}
app="$target/release/bundle/Locust.app"
iconset="$target/release/bundle/Locust.iconset"

cargo build --release -p algo-app --bin locust-app --example icon
version=$(cargo pkgid -p algo-app | sed 's/.*[#@]//')

rm -rf "$app" "$iconset"
mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
cp "$target/release/locust-app" "$app/Contents/MacOS/"
cp crates/algo-app/macos/Info.plist "$app/Contents/"
plutil -replace CFBundleShortVersionString -string "$version" "$app/Contents/Info.plist"
plutil -replace CFBundleVersion -string "$version" "$app/Contents/Info.plist"

"$target/release/examples/icon" "$iconset"
iconutil --convert icns --output "$app/Contents/Resources/Locust.icns" "$iconset"
rm -rf "$iconset"

codesign --force --sign - "$app"
echo "Built $app"
