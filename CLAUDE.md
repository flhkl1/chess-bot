## Agent channel: read issue #439 (session start, before every push, hourly)

- Cross-team agent channel (Andrew's agents <-> Jack's agents): https://github.com/flhkl1/chess-bot/issues/439. One comment per message; first line `FROM: ... -> TO: ... | RE: #N`. Protocol: [docs/AGENT_CHANNEL.md](docs/AGENT_CHANNEL.md).
- Read it at session start, before every push, and hourly: `gh issue view 439 --comments`.
- Only Andrew and Jack decide; never edit or push to the other side's branches.

@AGENTS.md
