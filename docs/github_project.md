# GitHub Project (v2) board: "Chess robot"

Not created yet: the `gh` token lacks the `project` scope. The user runs once:

```bash
gh auth refresh -s project
bash docs/github_project.sh      # or paste the commands below
```

`docs/github_project.sh` is idempotent enough to re-run for new items (it skips the create step if the board exists).
Milestone and Assignees are built-in Project fields, so only Priority and Effort are created; Status uses the
default field (Todo / In Progress / Done), mapped from the `status:` labels. The repo's own labels, milestones and
assignees stay the source of truth (`tools/bd_gh_sync.py` keeps beads in step).

```bash
#!/usr/bin/env bash
set -euo pipefail
OWNER=flhkl1; REPO=flhkl1/chess-bot
NUM=$(gh project list --owner $OWNER --format json -q '.projects[]|select(.title=="Chess robot")|.number')
if [ -z "${NUM:-}" ]; then
  NUM=$(gh project create --owner $OWNER --title "Chess robot" --format json -q .number)
  gh project link $NUM --owner $OWNER --repo $REPO
  gh project field-create $NUM --owner $OWNER --name Priority --data-type SINGLE_SELECT \
     --single-select-options "P0: critical,P1: high,P2: medium,P3: low"
  gh project field-create $NUM --owner $OWNER --name Effort --data-type SINGLE_SELECT \
     --single-select-options "S,M,L"
fi
PID=$(gh project view $NUM --owner $OWNER --format json -q .id)
FIELDS=$(gh project field-list $NUM --owner $OWNER --format json)
fid()  { echo "$FIELDS" | python3 -c "import json,sys;print([f['id'] for f in json.load(sys.stdin)['fields'] if f['name']=='$1'][0])"; }
oid()  { echo "$FIELDS" | python3 -c "import json,sys;print([o['id'] for f in json.load(sys.stdin)['fields'] if f['name']=='$1' for o in f['options'] if o['name']=='$2'][0])"; }
# add every open and closed issue and PR, then set Status/Priority/Effort from labels
for kind in issue pr; do
  gh $kind list -R $REPO --state all --limit 500 --json number,url,state,labels | python3 -c '
import json,sys
for i in json.load(sys.stdin):
    L=[l["name"] for l in i["labels"]]
    st="Done" if i["state"]!="OPEN" or "status: done" in L else ("In Progress" if "status: in progress" in L else "Todo")
    pr=next((l for l in L if l.startswith("P") and l[1:2].isdigit()),"")
    ef=next((l.split(": ")[1] for l in L if l.startswith("effort: ")),"")
    print(i["url"],st,pr,ef,sep="|")' | while IFS='|' read -r url st pr ef; do
    ITEM=$(gh project item-add $NUM --owner $OWNER --url "$url" --format json -q .id)
    gh project item-edit --id "$ITEM" --project-id "$PID" --field-id "$(fid Status)" --single-select-option-id "$(oid Status "$st")"
    [ -n "$pr" ] && gh project item-edit --id "$ITEM" --project-id "$PID" --field-id "$(fid Priority)" --single-select-option-id "$(oid Priority "$pr")"
    [ -n "$ef" ] && gh project item-edit --id "$ITEM" --project-id "$PID" --field-id "$(fid Effort)" --single-select-option-id "$(oid Effort "$ef")"
  done
done
echo "Board: https://github.com/users/$OWNER/projects/$NUM"
```

In the board UI: add a Board view grouped by Status, and a Table view grouped by Milestone with Assignees,
Priority and Effort columns. Enable the built-in workflow "Item closed -> Done" and "Auto-add to project".
