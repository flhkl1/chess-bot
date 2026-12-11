"""Who is connected to the robot PC and what they run: the panel's Activity tab (Firestore status/activity).

Collected by agent.py every TICK_S seconds from three places:
  connections  the shells/{id} documents in state "open" (shell.py: Terminal tab, chessbot run / put / get / attach);
               ones opened before the shell service last started are closed here (it restarted under them);
               and the SSH sessions on the home network (chessbot-ssh.service: "sshd: jack@pts/N" or "@notty")
  sessions     the web tmux sessions (tmux -L web) with the program in front in each
  jobs         the programs people started remotely (an ancestor is a web tmux pane, or the process carries
               CHESSBOT_WEB_USER, which shell.py sets), and every robot program, remote or started at the PC itself
The document is written only when something changed (and every REFRESH_S), so an idle PC costs no writes.
"""
import json
import os
import re
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

from firebase_admin import firestore
from google.cloud.firestore_v1.base_query import FieldFilter

TICK_S, REFRESH_S = 10, 300
NOISE = {"bash", "sh", "dash", "zsh", "sleep", "ps", "grep", "cat", "tee", "head", "tail", "timeout", "flock", "env",
         "sudo", "less", "watch", "script"}
HZ = os.sysconf("SC_CLK_TCK")
BOOT = next(int(line.split()[1]) for line in open("/proc/stat") if line.startswith("btime"))


def processes():
    """{pid: {ppid, tpgid, name, start (epoch s), cmd}} for this user's processes."""
    out, uid = {}, os.getuid()
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            if os.stat(f"/proc/{d}").st_uid != uid:
                continue
            st = Path(f"/proc/{d}/stat").read_text()
            f = st[st.rindex(")") + 2:].split()   # fields from 3 (state) on: ppid is 4, tpgid 8, starttime 22
            cmd = Path(f"/proc/{d}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
            out[int(d)] = {"ppid": int(f[1]), "tpgid": int(f[5]), "name": st[st.index("(") + 1:st.rindex(")")],
                           "start": BOOT + int(f[19]) / HZ, "cmd": cmd}
        except (OSError, ValueError, IndexError):
            continue
    return out


def web_user(pid):
    try:
        for kv in Path(f"/proc/{pid}/environ").read_bytes().split(b"\0"):
            if kv.startswith(b"CHESSBOT_WEB_USER="):
                return kv.split(b"=", 1)[1].decode()
    except OSError:
        pass
    return ""


def noise(p):
    return p["name"] in NOISE or p["name"].startswith("tmux")


def service_started(unit):
    """When a systemd user unit last started (epoch s), 0 if unknown."""
    try:
        mono = int(subprocess.run(["systemctl", "--user", "show", unit, "-p", "ActiveEnterTimestampMonotonic", "--value"],
                                  capture_output=True, text=True, timeout=5).stdout.strip() or 0) / 1e6
    except (OSError, ValueError, subprocess.TimeoutExpired):
        return 0
    return time.time() - (time.monotonic() - mono) if mono else 0


class Activity:
    def __init__(self, db, robot_procs, panel_by):
        """panel_by(): who started the Robot tab's current job (its programs are this process's children)."""
        self.db, self.robot, self.panel_by = db, re.compile(robot_procs), panel_by
        self.mu, self.open, self.swept, self.fix = threading.Lock(), {}, set(), set()
        old = (db.document("status/activity").get().to_dict() or {}).get("recent", [])
        self.recent = deque(old, maxlen=25)
        self.owners, self.owners_t, self.last, self.last_t = {}, 0.0, None, 0.0
        self.ssh_prev = {}   # pid -> connection entry of the SSH sessions seen at the last tick
        self.watch = db.collection("shells").where(filter=FieldFilter("state", "==", "open")).on_snapshot(self.on_open)

    def on_open(self, docs, changes, read_time):
        with self.mu:
            for ch in changes:
                sid, d = ch.document.id, ch.document.to_dict() or {}
                if ch.type.name == "REMOVED":
                    old = self.open.pop(sid, None)
                    if old and sid not in self.swept:
                        self.recent.appendleft({**old, "closed": int(time.time())})
                    continue
                at = d.get("opened_at")
                entry = {"by": d.get("by", ""), "client": d.get("client") or "web", "mode": d.get("mode") or "?",
                         "detail": str(d.get("detail") or "")[:400], "since": int(at.timestamp()) if at else int(time.time())}
                end = d.get("closed_at")
                if end is not None:   # closed already: an older shell.py let the "closed" write overtake the "open" one
                    self.open.pop(sid, None)
                    if sid not in self.swept and time.time() - end.timestamp() < 120:
                        self.recent.appendleft({**entry, "closed": int(end.timestamp())})
                    self.swept.add(sid)
                    self.fix.add(sid)
                    continue
                self.open[sid] = entry

    def owner_of_session(self, name):
        if time.time() - self.owners_t > 60:
            emails = (self.db.document("access/allowlist").get().to_dict() or {}).get("emails", [])
            self.owners, self.owners_t = {"web-" + re.sub(r"[^a-z0-9_-]", "_", e.split("@")[0]): e for e in emails}, time.time()
        return self.owners.get(name, name)

    def tick(self):
        started = service_started("chessbot-shell.service")
        with self.mu:
            stale = [sid for sid, c in self.open.items() if started and c["since"] < started - 5 and sid not in self.swept]
            conns = sorted((c for sid, c in self.open.items() if sid not in stale), key=lambda c: c["since"])
        for sid in stale:   # opened before the shell service restarted: that connection is gone
            self.swept.add(sid)
            self.db.document(f"shells/{sid}").update({"state": "closed", "note": "the shell service restarted"})
        with self.mu:
            fix, self.fix = self.fix, set()
        for sid in fix:     # records left "open" by the write race: set them right
            self.db.document(f"shells/{sid}").update({"state": "closed"})

        ps = processes()
        ssh = {}
        for pid, p in ps.items():
            if p["name"] == "sshd" and re.match(r"sshd: \S+@(pts/\d+|notty)$", p["cmd"]):
                kids = [k for k, q in ps.items() if q["ppid"] == pid]
                who = next((u for u in map(web_user, kids) if u), "")
                interactive = "@pts/" in p["cmd"]
                ssh[pid] = {"by": who, "client": "ssh", "mode": "shell" if interactive else "run",
                            "detail": "" if interactive or not kids else ps[kids[0]]["cmd"][:400], "since": int(p["start"])}
        with self.mu:
            for pid, c in self.ssh_prev.items():
                if pid not in ssh:
                    self.recent.appendleft({**c, "closed": int(time.time())})
        self.ssh_prev = ssh
        conns = sorted(conns + list(ssh.values()), key=lambda c: c["since"])
        try:
            out = subprocess.run(["tmux", "-L", "web", "list-panes", "-a", "-F",
                                  "#{session_name}\t#{session_attached}\t#{pane_pid}\t#{session_activity}"],
                                 capture_output=True, text=True, timeout=5).stdout
        except (OSError, subprocess.TimeoutExpired):
            out = ""
        pane_owner, sessions = {}, []
        for line in out.splitlines():
            name, attached, pane, act = (line.split("\t") + ["", "", "", ""])[:4]
            if not pane.isdigit():
                continue
            owner = self.owner_of_session(name)
            pane_owner[int(pane)] = owner
            fg = ps.get(ps.get(int(pane), {}).get("tpgid", -1), {}).get("cmd", "")
            sessions.append({"name": name, "by": owner, "attached": attached not in ("", "0"),
                             "active": int(act or 0) // 60 * 60, "fg": fg[:240]})

        me = os.getpid()

        def owner(pid):
            """(who, via): via "terminal" (a web tmux pane), "robot tab" (the agent's job), "remote" (CHESSBOT_WEB_USER)."""
            p = pid
            for _ in range(64):
                if p in pane_owner:
                    return pane_owner[p], "terminal"
                if p == me:
                    return self.panel_by(), "robot tab"
                if p not in ps or p <= 1:
                    break
                p = ps[p]["ppid"]
            who = web_user(pid)
            return who, "remote" if who else "at the PC"

        jobs = []
        for pid, p in ps.items():
            if noise(p) or pid == me:
                continue
            robot = bool(self.robot.search(p["cmd"]))
            top = p["ppid"] in ps and noise(ps[p["ppid"]])   # the top of a job: started from a shell or tmux
            if not (top or robot):
                continue
            who, via = owner(pid)
            if who or robot:
                jobs.append({"by": who, "via": via, "cmd": p["cmd"][:300], "started": int(p["start"]), "robot": robot, "pid": pid})
        jobs = sorted(jobs, key=lambda j: j["started"])[:60]

        doc = {"connections": conns, "sessions": sessions, "jobs": jobs, "recent": list(self.recent)}
        key = json.dumps(doc, sort_keys=True)
        if key != self.last or time.time() - self.last_t > REFRESH_S:
            self.db.document("status/activity").set({**doc, "at": firestore.SERVER_TIMESTAMP})
            self.last, self.last_t = key, time.time()
