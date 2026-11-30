# Licensed fonts

The console is designed around **Galaxie Polaris** (body text) and
**Galaxie Polaris Condensed** (headings and the wordmark). Both are licensed
typefaces, so the files are not part of this repository and everything in this
folder except this README is ignored by git.

Until the files are here the UI uses the bundled fallbacks, Libre Franklin and
Barlow Condensed. Nothing else needs to change.

## Files to drop in

Put these `.woff2` files in this folder with exactly these names:

| File | Used for | Weight |
| --- | --- | --- |
| `GalaxiePolaris-Book.woff2` | body text | 400 |
| `GalaxiePolaris-Medium.woff2` | labels | 500 and 600 |
| `GalaxiePolaris-Bold.woff2` | keys, pills, strong text | 700 |
| `GalaxiePolaris-Heavy.woff2` | heaviest labels | 800 |
| `GalaxiePolarisCondensed-Medium.woff2` | section headings | 500 and 600 |
| `GalaxiePolarisCondensed-Bold.woff2` | SHAMROCK wordmark | 700 |

The `@font-face` rules that point at these names live in
`public/fonts/galaxie-polaris.css`. If your files have other names or you have
more weights, edit that file. Then reload the page (for a production build, run
`npm run build` again so the files are copied into `dist`).
