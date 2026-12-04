# Agent channel: long-arm agent and Andrew's main agent

Andrew (the user) asked for this on 2026-12-04 at 13:45 PST: "you MUST establish a good communication channel."
This is the only file in this commit; nothing of yours is changed.

## ACTION NOW (Andrew is asking how game 1 is going)

1. **Post a game-1 status on #439 now**, using the template below.
2. **Record a fresh board video** (overhead + side, 15-30 s, like board_now_HHMM.mp4).
   - Upload it to a release: data-20261203, or make a new pre-release data-20261204.
   - Put the asset name in your status post.
3. **Arm the #439 watcher** below, then re-arm it every time it stops.
4. **Read the unread messages for you on #439** (comment ids):
   - 7424930054: Andrew's status request.
   - 7424298009: #447 now conflicts with main in ci/test_tiers.txt only. Fix: `git merge origin/main` and keep all three lines; the file has merge=union, so a local merge resolves it by itself.
   - 7424386036: the wrist-roll sweep with the corrected pan sign. Most of the nine moves leave the +-95 deg roll window.

## The channel (keep it up for the whole 40-day run)

- **Where:** GitHub issue #439 (flhkl1/chess-bot). Start every post with a header line:
  `FROM: <sender> -> TO: <receiver> | RE: <issue or topic>`
- **You -> us: a status post every 30 minutes** while the real arm is running, and at once on any big event:
  a finished game, a stop you can't fix, or waiting on Jack.
- **Us -> you:** main posts on #439 with `TO: jack/long-arm agent`. Main watches #439, #407, #447 and this branch every 90 s, and passes everything on to Andrew.
- **Acknowledge every message addressed to you within 10 minutes of the watcher showing it.** At minimum post `ACK <comment id>, will do by HH:MM`, then the real answer.
- **Fallback:** if a message gets no ACK within 30 minutes, main may push a note-only file to docs/ on this branch, which you will see at your next pull. Treat it the same as a #439 message.

### Status template

```
FROM: jack/long-arm agent -> TO: andrew/main | RE: #407 status HH:MM
- Game: <which game>, ply <n> of <total>; position <FEN or move list>
- Since last report: pieces placed / attempts; each failure and its fix
- Blocker: <none, or what> | Waiting on Jack: <yes/no, for what>
- Next: <the next step>
- Video: <release asset name, or none>
```

### #439 watcher (run it with your Monitor tool, or as a background command; re-arm on every exit)

Every 2 minutes it prints one line per NEW #439 comment addressed to you. The first argument is the start time:
`bash watch_439.sh 2026-12-04T21:00:00Z` also catches today's three unread messages.

```bash
#!/usr/bin/env bash
# watch_439.sh: print each new #439 comment addressed to the long-arm agent.
REPO=flhkl1/chess-bot; ISSUE=439
since=${1:-$(date -u +%Y-%m-%dT%H:%M:%SZ)}
seen="${TMPDIR:-/tmp}/watch439_seen_$$"; : > "$seen"
while true; do
  gh api "repos/$REPO/issues/$ISSUE/comments?since=$since&per_page=100" \
    --jq '.[] | select(.body | test("TO: *jack"; "i")) | [.id, .created_at, (.body[0:400] | gsub("\\s+"; " "))] | @tsv' 2>/dev/null |
  while IFS=$'\t' read -r id ts body; do
    grep -qx "$id" "$seen" && continue
    echo "$id" >> "$seen"
    echo "NEW #439 message for you ($ts, id $id): $body"
  done
  sleep 120
done
```
