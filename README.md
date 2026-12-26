# Vincent Poitier — personal website

Static site (HTML/CSS), served by GitHub Pages at https://vince77184.github.io

- `index.html` — English
- `fr.html` — Français
- `ar.html` — العربية (right-to-left)
- `es.html` — Español
- `ja.html` — 日本語
- `projects/` — one page per project and per language (`-fr`, `-es`, `-ja`, `-ar`)

## Biaxial rig simulation (`sim/`)

Shown in the `#simulation` section of `projects/bench-biaxial*.html`. Plain JavaScript, no library, no build.

- `sim/biaxial.js` — rig model, simulated text server (ETAT, INITIALE, LANCER, ARRET) and LabVIEW-style panel
  (prototype: as of December 2026 the real VI is designed but not built, so the texts must not say it exists)
- `sim/biaxial-text.js` — all texts, in the five languages
- `sim/biaxial.css` — styles, all scoped under `.bsim`

After editing one of these files, raise `?v=` in the five `bench-biaxial*.html` pages so browsers load the new version.
Simulated forces come from a rubber-like model: never present them as measurements.
