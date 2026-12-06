# Tracking conventions

Every open issue and PR carries the same metadata, in four places that must agree: GitHub labels, a milestone,
a GitHub Project (v2) item, and a bead. Roster and agent table: issue #347. This file supersedes the board part of
`docs/github_project.md`.

## Labels (exactly one of each unless noted)

| Group | Values | Meaning |
|---|---|---|
| `status:` | todo, in progress, blocked, needs user input, on hold, deprioritised, done | `in progress` only while someone works on it; `blocked` says in a comment what it waits on |
| priority | `P0: critical`, `P1: high`, `P2: medium`, `P3: low` | P0 blocks other work or the deadline |
| `type:` | bug, feature, experiment, hardware, data, docs, infra, tracking | the default GitHub `bug` label is not used any more |
| `area:` (one or more) | perception, cameras, rules, ik-player, arm, policy-pi05, print, real-robot, sim, dataset, docs, yolo, ci, rail | |
| owner | `agent: claude`, `team: jack`, `team: yuan`, `team: nathan`, `team: manni` | who owns it. Never push to a teammate's branch |
| `effort:` (optional) | S, M, L | hours / a day / several days |
| flags (any number) | `needs-user`, `needs-robot`, `needs owner`, `flag: re-land`, `flag: do-not-merge`, `flag: temp`, `flag: blocked-by-team` | `status: needs user input` implies `needs-user`. `needs owner` = no agent is actively assigned right now |

## Milestones

One per item: CI on GitHub + re-land; Sim fidelity + planner; Simul rail + table build; Long-arm real bring-up (Jack);
Perception (Yuan); VLA / SmolVLA (Manni); Print kit + arm structure; Final demo + report; Backlog / future ideas.
Due dates are set only when a real date is known. Proposed release tags when a milestone completes:
`milestone/<slug>-YYYYMMDD` on the merge commit that closes its last item.

## Project board

Private Project "chess-bot" (https://github.com/users/andrewboldi/projects/1), holding every open issue and PR.
Fields: Status, Priority, Owner, Agent (one of the live agents, or `team`), Area, Effort, Work type, Bead, Next step, CI, Flags,
Item kind, plus the built-in Milestone. Views: Board by Status, By Owner, By agent, Needs Andrew's decision,
PR merge queue, Roadmap by Milestone.

## Beads

`bd` is the tracker of record. Each open issue/PR has one canonical bead whose `external_ref` is `gh-N` (issue) or
`gh-pr-N` (PR); the issue or PR body names it on a line `Bead: cb-ID`. Never run `bd github sync`. Bead status mirrors
the GitHub status label:

| GitHub status | bead status |
|---|---|
| todo | open |
| in progress | in_progress |
| blocked, needs user input | blocked |
| on hold, deprioritised | deferred |
| done | closed |

## Keeping it current (every agent)

1. New issue or PR: set all labels above and a milestone, create the bead (`bd create ... --external-ref gh-N`), write
   `Bead: cb-ID` and `Refs #N` in the body (`pr_guard.py create` enforces the body), and tell the tracker agent so the
   Project item and the #347 row are added.
2. Changing state: change the `status:` label, then the bead (`bd update ID -s ...`).
3. Only the tracker agent edits the body of #347.
4. `python3 ~/.cache/claude-scratch/agents/track_audit.py` lists every violation and exits non-zero; it runs hourly.

## Archive tags

A closed-unmerged or superseded PR keeps its head under the tag `archive/pr-N` (tags only; branches are not pushed).
