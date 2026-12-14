# Vendored browser code for `locust preview`

These files are compiled into the `locust` binary with `include_str!`, so the preview window
works offline and needs no npm build. They are copied unchanged from the npm packages below,
except that the last line of each script (its `//# sourceMappingURL=` comment) is removed, since
the source maps are not shipped.

| File | Package | From | License |
| --- | --- | --- | --- |
| `xterm.js` | `@xterm/xterm` 6.0.0 | `lib/xterm.js` | MIT, `LICENSE-xterm` |
| `xterm.css` | `@xterm/xterm` 6.0.0 | `css/xterm.css` | MIT, `LICENSE-xterm` |
| `addon-fit.js` | `@xterm/addon-fit` 0.11.0 | `lib/addon-fit.js` | MIT, `LICENSE-addon-fit` |

Package tarballs checked against the npm registry's integrity values:

- `@xterm/xterm` 6.0.0: `sha512-TQwDdQGtwwDt+2cgKDLn0IRaSxYu1tSUjgKarSDkUM0ZNiSRXFpjxEsvc/Zgc5kq5omJ+V0a8/kIM2WD3sMOYg==`
- `@xterm/addon-fit` 0.11.0: `sha512-jYcgT6xtVYhnhgxh3QgYDnnNMYTcf8ElbxxFzX0IZo+vabQqSPAjC3c1wJrKB5E19VwQei89QCiZZP86DCPF7g==`

To update: `npm pack @xterm/xterm@VERSION @xterm/addon-fit@VERSION`, unpack, copy the same files,
drop the source-map line, and update this table.
