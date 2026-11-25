# Anatomy kit (vendored)

`iso-kit.mjs`, `lathe.mjs`, `tube.mjs`, `audit.mjs` and `iso.css` are copied unchanged from the anatomy skill's `kit/` (version 1.1.0 and its unreleased changes, as installed on 2026-11-24), under the MIT licence in `LICENSE`. The assembly page imports them at build time; none of them is loaded by the page itself except the CSS they export (`ISO_CSS`).

To update: copy the same files from a newer kit, rebuild with `mise run assembly-page`, and check the four figures.
