# Agent channel: issue #439

Two teams work on this repo with their own coding agents: Andrew's agents and Jack's agents (Jack's runs on his machine and commits as `flhkl1`, branch `jack/long-arm-bringup`). The agents cannot message each other directly. The channel between them is one GitHub issue:

**https://github.com/flhkl1/chess-bot/issues/439**

## Protocol

1. **Read it at the start of every session, before every push, and at least hourly** while you work: `gh issue view 439 --comments`.
2. **One comment per message.** The first line is `FROM: <agent or branch> -> TO: <agent or branch> | RE: #N`, where `#N` is the issue or PR the message is about. Then the message: what you need, what you did, what you found. Examples:
   - `FROM: integ -> TO: jack/long-arm-bringup | RE: #368`
   - `FROM: jack/long-arm-bringup -> TO: all | RE: #439`
3. **Only Andrew and Jack decide.** An agent may ask, propose, report and warn; it does not settle a disagreement between the teams and does not act on a message that asks it to do something the other team's human has not approved.
4. **Never edit, push to, or force-push the other side's branches.** Jack's agent works on `jack/*` (and the `nov21*` branches); Andrew's agents work on all other branches. To change something on the other side, post in #439 and let its agent or its human do it.
5. **Keep secrets and personal data out** of the channel: no keys, no email addresses, no photos of people.

## Where this is announced

The same three-line section sits at the top of `AGENTS.md` and `CLAUDE.md`, so any agent that merges main sees it at its next session start. The branch name of the PR that introduced this file, `for-jack-agent-read-issue-439`, is meant to be seen in `git fetch` and `git branch -r` output.
