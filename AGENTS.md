# Agent instructions

Read [CONTRIBUTING.md](CONTRIBUTING.md); it is mandatory for every agent working in this repo.

## Issue Tracking

This project uses **bd (beads)** for issue tracking. Issue/PR `#N` on GitHub is bead `cb-N`.
Run `bd prime` for workflow context (after every compaction or new session).

**Quick reference:**
- `bd ready` - Find unblocked work
- `bd update cb-N --status in_progress` - Start work; `bd close cb-N -r "why"` - Complete it
- `bd create "Title" --type task --priority 2` - Create issue (then open the GitHub issue and sync)
- `python3 tools/bd_gh_sync.py` - Sync with GitHub issues and PRs after every change (`--dry-run` to preview)

Do NOT run `bd github sync/push/pull` (it overwrites GitHub titles) and do NOT install bd git hooks
(`.git/hooks` is shared by all worktrees). Do not hand-edit `.beads/issues.jsonl`.
