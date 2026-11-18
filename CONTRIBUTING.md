# Contributing

These are rules, not suggestions. Agents and humans both follow them. CI
(`.github/workflows/beads.yml`) fails a PR that does not link an issue and a bead.

## 1. Track every piece of work in beads, linked to a GitHub issue

We use [beads](https://github.com/steveyegge/beads) (`bd` 1.0.4) as the working tracker and GitHub as the
source of truth. Every issue and every PR has a bead with the same number: **issue or PR `#N` is bead `cb-N`**
(GitHub shares one number space for both). The bead's external ref is `gh-N` (issue) or `gh-pr-N` (PR).
Labels, milestone, assignee, status and priority are mirrored both ways by `tools/bd_gh_sync.py`.

1. No work without an issue. If none exists, open one (`gh issue create`) with labels (section 3) and a
   milestone, then run `python3 tools/bd_gh_sync.py` to get its bead.
2. Start: `bd ready`, then `bd update cb-N --status in_progress` (or `--claim`).
3. Work. Dependencies: `bd dep add cb-A cb-B` (A blocked by B) and also record it in `docs/beads_deps.txt`.
4. Finish: `bd close cb-N -r "why"`.
5. **After any bd change, and before you open or update a PR, run `python3 tools/bd_gh_sync.py`**
   (`--dry-run` previews). It pushes your status/priority changes to GitHub labels and pulls everyone else's.
   It is idempotent. Do not edit beads by hand-editing `.beads/issues.jsonl`.
6. **Never run `bd github sync`.** It writes bead titles over GitHub issues and creates duplicates.
   `bd github pull/push/sync` are banned; use the script. (`bd` has no token here; the script uses `gh`.)

### Setup on a fresh clone or worktree

```bash
git config beads.role maintainer         # silences a bd warning
bd bootstrap --yes                       # creates the local bd database from .beads/issues.jsonl
bd config set github.owner flhkl1 && bd config set github.repo chess-bot   # only if bd asks; the script does not need them
python3 tools/bd_gh_sync.py              # refresh from GitHub (needs `gh auth login`)
bd ready
```

How it is stored: `bd` keeps ONE embedded Dolt database in the `.beads/` of the **main checkout** (git common
dir). Every worktree on this machine shares it automatically (`bd where` shows the path); parallel writers
work. The database itself is git-ignored. What is committed: `.beads/config.yaml`, `metadata.json`,
`.gitignore`, and a snapshot `.beads/issues.jsonl` that `bd bootstrap` restores on a new clone. Other
machines are reconciled through GitHub, which wins (the sync rebuilds everything). Refresh the snapshot with
`bd export -o .beads/issues.jsonl` only in a PR whose purpose is that refresh (it changes on every edit,
so feature PRs must not touch it). Git hooks are NOT installed: `.git/hooks` is shared by every worktree.
Run `bd prime` at session start (or after context compaction) for workflow context.

## 2. Commits and branches

- Small commits. Reference the bead and issue in the subject or body: `cb-28 (#28): add clock press`.
- Fetch before push: `git fetch origin` then rebase/merge, then push. Teammates' agents push in parallel.
- End every commit message with the trailers:
  ```
  Co-Authored-By: <model name> <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_<id>
  ```
- Never commit YouTube frames or videos (keep them local and gitignored); do not commit secrets or tokens.
- One branch per piece of work, in its own worktree. Do not touch other agents' branches.

### Worktrees

Create worktrees with sparse checkout so the 2.7 GB `dataset/images/` is not materialised (check `df -h /` first):

```bash
git fetch origin
git worktree add --no-checkout ../chess-bot-NAME -b NAME origin/main
cd ../chess-bot-NAME
git sparse-checkout set --no-cone '/*' '!/dataset/images/'
git checkout NAME
```

## 3. Pull requests

Every PR must:

- have a body containing `Closes #N` (or `Refs #N`) **and** the bead `cb-N`; CI checks this;
- carry the label taxonomy: one `type:` (`experiment|feature|hardware|data|docs|infra|tracking`, plus `bug`
  when applicable), at least one `area:` (`perception|cameras|rules|ik-player|policy-pi05|arm|print|sim|real-robot|dataset|yolo|docs`),
  one priority (`P0: critical|P1: high|P2: medium|P3: low`), one `status:`
  (`todo|in progress|blocked|on hold|needs user input|done|deprioritised`), one `effort: S|M|L`, and `agent: claude` if an agent did it;
- have a milestone (M1 Data & perception, M2 Nov 21 decision, M3 Robot build & integration, M4 Final results) and the assignee `andrewboldi`;
- end with `Generated with Claude Code` and the session URL when an agent wrote it;
- get **progress comments on the PR at every milestone, ALWAYS** (what was done, numbers, what is next).
  Brief any subagent to do the same.

## 4. Experiments and results

- GPU use goes through `dibs` (`dibs submit --cpus N --mem G --vram G --time T -- cmd`). GPU processes started
  any other way are killed. CPU- or RAM-heavy work longer than a minute or two also goes through `dibs`.
- The laptop must stay awake with the lid open during training: closing it suspends the machine and freezes
  CUDA jobs. Long runs need checkpoint, resume and a watchdog.
- Present results as a `feh` deck: an overview slide first and a caption on every slide. Link the deck from the
  subproject README (a "Results & presentation" section) and from `docs/PRESENTATIONS.md`. Decks that show
  YouTube frames stay local and gitignored.
- **All-green requirement:** the reach target is at most 15 degrees tilt on every square (including VLA
  training and data). Report any configuration that misses it as not meeting the requirement.
- **Never command the real arm without the user present.** Agents prepare scripts and directions only.

## 5. Agent quick start

```bash
bd prime && bd ready
bd update cb-N --status in_progress
# ... small commits mentioning cb-N and #N ...
bd close cb-N -r "done, PR #M"
python3 tools/bd_gh_sync.py
```
