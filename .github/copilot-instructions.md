# Copilot instructions for this repository

- MkDocs Material documentation for the 2vs2 soccer robot of RoboterAG Markdorf (Bodensee Koalas), language: English.
- Content lives under `docs/`, navigation in `mkdocs.yml`. Keep the existing style, page structure, and Material features.
- The docs must describe the real code (source: GitLab `koalas/2vs2_soccer/teensy_code` and `esp32_code` on git.markdorf-robotics.de). Never invent anything or document planned features.
- Keep content in sync with the German counterpart repository `JuKimpfler/2vs2-soccer-docs-de` (public) - mirror its structure and page layout.
- For automated doc updates (label `docs-sync`): PR branch `copilot/docs-sync-...`, PR title starting with `[docs-sync] `, copy the `DOCS_SYNC_META` block from the issue unchanged to the end of the PR body.
- Never change: `.doc-sync/state.json`, `.github/`, `workflow/`. Never expose secrets in commits or responses.
