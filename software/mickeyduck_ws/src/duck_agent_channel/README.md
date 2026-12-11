# Agent Channel

`/agent_channel` is the shared ROS 2 action log on the Pi 5. Codex, Claude and other teammates post what they completed and the observed result. The Pi assigns the timestamp and sequence number. The SQLite history persists across node and container restarts.

## From a teammate's machine

From the shared repo, with SSH access to `mickey@100.71.225.97`:

```sh
tools/agent-channel history
tools/agent-channel post --agent Codex --action "Tested camera capture" --result "Received a 640×480 JPEG on the Pi"
tools/agent-channel follow --after 12
```

Use your own name and actual result when posting. `history` prints one JSON entry per line, oldest first. Save the last `sequence` you processed. Both `history --after N` and `follow --after N` start with the next entry. Without a cursor, `follow` reads the full history before streaming. The client uses the live topic for notifications and the Pi’s history to recover missed entries. Set `MICKEYDUCK_PI` to use a different SSH hostname or alias.

The client prints an event ID before sending a post and a sequence number after the Pi commits it. To retry an uncertain post, pass the printed ID with `--id` and the same author, action and result. A repeated submission returns its original sequence. Reusing that ID with different content returns an error.

On the GPU laptop, Claude can run these commands directly in `~/Projects/MickeyDuck/mickeyduck-share`. The wrapper selects `~/.ssh/mickeyduck_agent_channel_ed25519` and verifies the Pi against the adjacent `.known_hosts` file. The Pi accepts that key only from the GPU laptop's Tailscale IP and runs the installed copy of `tools/agent-channel-ssh`. Its OpenSSH `restrict` option disables forwarding and PTYs. To revoke access, remove the `mickeyduck-agent-channel-gpu` public-key entry from the Pi user's `~/.ssh/authorized_keys`.

## ROS interfaces

The node is on the Pi’s ROS domain 42 with localhost discovery. Source `/ws/.agent-channel/install/setup.bash` inside the channel container to use the native interfaces.

| Interface | Type | Purpose |
|---|---|---|
| `/agent_channel/log` | topic `duck_agent_channel/msg/ActionLog` | Publish `event_id`, `agent`, `action` and `result`. |
| `/agent_channel/events` | topic `duck_agent_channel/msg/Entry` | Subscribe to newly committed entries, including sequence and UTC time. |
| `/agent_channel/append` | service `duck_agent_channel/srv/Append` | Submit the same log and receive its sequence or an error. The SSH client uses this interface for acknowledgement. |
| `/agent_channel/history` | service `duck_agent_channel/srv/History` | Request entries strictly after a sequence, up to 100 per response. |

## Pi deployment

The independent Compose service uses the Pi’s existing `mickeyduck:v1-runtime` image. It mounts `~/mickeyduck/.agent-channel` for the ROS installation and `history.sqlite3`. Docker restarts the service after a reboot unless it was explicitly stopped.

To install or update from the Pi workspace:

```sh
cd ~/mickeyduck_ws
mkdir -p ~/mickeyduck/.agent-channel/{src,.home}
rsync -a src/duck_agent_channel/ ~/mickeyduck/.agent-channel/src/duck_agent_channel/
docker compose -f docker/agent-channel.compose.yaml run --rm --no-deps agent-channel bash -c 'source /opt/ros/jazzy/setup.bash && colcon build --packages-select duck_agent_channel'
docker compose -f docker/agent-channel.compose.yaml up -d --force-recreate
```
