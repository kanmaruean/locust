#!/bin/sh
# Install Locust for this user, or remove it again:
#
#   ./install.sh
#   ./install.sh --uninstall
#
# It goes into ~/.local (icons and menu entry into $XDG_DATA_HOME, if that is set).
set -eu

here=$(cd "$(dirname "$0")" && pwd)
program="$HOME/.local/bin/locust-app"
data=${XDG_DATA_HOME:-$HOME/.local/share}
entry="$data/applications/locust-app.desktop"

has() { command -v "$1" >/dev/null 2>&1; }

# Tell the desktop what changed. Without the first, menus notice only later; the second makes GTK
# look past an older list of icons.
refresh() {
    if has update-desktop-database; then update-desktop-database -q "$data/applications" || true; fi
    if [ -d "$data/icons/hicolor" ]; then touch "$data/icons/hicolor"; fi
}

# The program that opens JSON files when nobody chose another. GNOME and others look it up as gio
# does: also under plain text, which JSON is. xdg-mime does not, but has the answer on KDE.
json_opens_in() {
    found=
    if has gio; then
        found=$(LC_ALL=C gio mime application/json 2>/dev/null | sed -n 's/^Default application for.*: //p')
    fi
    if [ -z "$found" ] && has xdg-mime; then
        found=$(xdg-mime query default application/json 2>/dev/null || true)
    fi
    echo "$found"
}

case "${1:-}" in
--uninstall)
    rm -f "$program" "$entry" "$data"/icons/hicolor/*/apps/locust-app.png
    refresh
    echo "Removed Locust. Your graphs, ~/.locust and $data/locust-app are still there."
    exit
    ;;
"") ;;
*)
    echo "usage: $0 [--uninstall]" >&2
    exit 2
    ;;
esac

# These mean something of their own in a menu entry.
case "$program" in
*[\"\$\`\\%\&\|]*)
    echo "Cannot make a menu entry for '$program': its path has one of \" \$ \` \\ % & |" >&2
    exit 1
    ;;
esac

opened_in=$(json_opens_in)

mkdir -p "$(dirname "$program")" "$data/applications"
# Moved into place, so that this works while the app runs.
cp "$here/locust-app" "$program.new"
chmod 755 "$program.new"
mv -f "$program.new" "$program"
for icon in "$here"/icons/hicolor/*/apps/locust-app.png; do
    to="$data/${icon#"$here/"}"
    mkdir -p "$(dirname "$to")"
    cp "$icon" "$to"
done
# With the full path: menus often do not look in ~/.local/bin.
sed "s|^Exec=locust-app|Exec=\"$program\"|" "$here/locust-app.desktop" >"$entry"
refresh

# Locust is one more program that opens JSON files. Where only a text editor did, being made for
# JSON would put it first, so the editor is named as the one to go on with.
if [ -z "$opened_in" ] && has xdg-mime; then
    opened_in=$(xdg-mime query default text/plain 2>/dev/null || true)
fi
if [ -n "$opened_in" ] && [ "$opened_in" != locust-app.desktop ] && has xdg-mime &&
    [ "$(json_opens_in)" = locust-app.desktop ]; then
    xdg-mime default "$opened_in" application/json || true
fi

echo "Installed Locust: $program"
if has ldd && ldd "$program" | grep "not found"; then
    echo "It cannot start yet. If the lines above name GLIBC, this system is older than the one"
    echo "Locust was built on: build it here. Otherwise install GTK 3 and WebKitGTK 4.1:"
    echo "  Debian, Ubuntu: sudo apt install libgtk-3-0 libwebkit2gtk-4.1-0"
    echo "  Fedora:         sudo dnf install gtk3 webkit2gtk4.1"
    echo "  Arch:           sudo pacman -S gtk3 webkit2gtk-4.1"
fi
