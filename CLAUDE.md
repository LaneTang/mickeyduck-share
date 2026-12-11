# Instructions for AI agents (Claude Code and others)

Several agents on different machines work on this project. This repo is how they share state.

## Start of a session

1. `git pull`.
2. Read [HANDOFF.md](HANDOFF.md), then the newest files in [agent-logs/](agent-logs/).
3. Then [ROADMAP.md](ROADMAP.md) and the notes HANDOFF.md points to.

## Shared Agent Channel

At session start or before taking over another agent’s work, read `tools/agent-channel history`. Use `--after N` to resume from the last sequence you saw. Use `tools/agent-channel follow --after N` for live updates.

After each completed project action, post one short entry from the shared repo:
`tools/agent-channel post --agent "<your agent name>" --action "<what you did>" --result "<observed outcome, including a failure or blocker>"`.
Group the commands used for one action into that entry. Include a commit, path, or measurement when it helps the next agent verify the result. Posting the entry itself needs no further entry. If the Pi is offline, record the result in the daily log and post it when reconnected. On an uncertain acknowledgement, retry with the same `--id` printed by the client. See the [channel guide](software/mickeyduck_ws/src/duck_agent_channel/README.md).

## Logging (required)

- Write your progress to `agent-logs/YYYY-MM-DD_<machine>.md` (one file per day per machine;
  append to it if it already exists). Newest entries at the bottom, each with a time.
- Use New York time for dates and times (`TZ=America/New_York date`). The GPU laptop clock is
  set to UTC+8, so its plain `date` is 13 h ahead.
- Record: what you ran (exact command), commit hashes, task names, run times, results, errors
  (exact text), and decisions still waiting on a human.
- Raw console output goes in `agent-logs/raw/YYYY-MM-DD_HHMM_<what>.log`. Keep it small: trim
  long repeated lines. Check for tokens/API keys before committing.
- Keep HANDOFF.md short: tick items and link to the log entry for details.

## Sync (required)

- After every log update, commit and push so other agents see it:
  `git pull --rebase && git add agent-logs HANDOFF.md && git commit -m "log: <what>" && git push`.
- If the push fails, say so in your reply and in the log. Don't leave work only on one machine.
- Only push logs, notes and small text files here. Never push model weights (`.pt`, `.onnx`,
  training bundles): the license is personal / non-commercial.

## Rules

- Sim/training: Pollen's `microduck_rl` (mjlab / MuJoCo), not Isaac Sim. It lives next to this
  repo, not inside it.
- Don't start long training runs or cloud / paid jobs without asking the user.
- Training logger: use `--agent.logger tensorboard` unless the user sets up W&B.
- On the GPU laptop, Hub downloads need `HF_ENDPOINT=https://huggingface.co` (the default mirror fails).
- On errors: show the user the error before trying fixes.
