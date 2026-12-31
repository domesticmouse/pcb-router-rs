## Agent skills

### Issue tracker

Issues and specs are tracked in GitHub Issues (`domesticmouse/pcb-router-rs`) via the `gh` CLI. See `docs/agents/issue-tracker.md`.

### Triage labels

Default five canonical roles (`needs-triage`, `needs-info`, `ready-for-agent`, `ready-for-human`, `wontfix`). See `docs/agents/triage-labels.md`.

### Domain docs

Single-context layout (`GLOSSARY.md` and `docs/adr/` at the repo root). See `docs/agents/domain.md`. When authoring or updating ADRs and design docs (`docs/adr/`, `docs/designs/`), link directly to the implementing source files with relative Markdown links so drift checks stay fast and cheap.

### Research docs

Land research reports (including Wayfinder `research` tickets) onto `main` at `docs/research/<slug>.md` (no date prefix) via a pull request, overriding Wayfinder's unmerged `research/<name>` branch default. Link tickets and maps to `docs/research/<slug>.md` on `main` (or the PR while open).
