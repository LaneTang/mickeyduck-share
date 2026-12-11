# Bench command ownership

The client that starts a policy run receives its private `command_token`. Include that token with every `/api/policy/cmd` request and with settings changes while the run is active. Requests with a missing, stale or different token are rejected without changing the command or refreshing its heartbeat. A new run starts at zero command and rotates the token; stop, E-stop and faults revoke it. Stop and E-stop remain callable by any dashboard client.

```python
started = post("/api/policy/start", {"mode": "live"})
token = started["command_token"]
# Refresh at the existing 200 ms interval while intentionally controlling this run.
post("/api/policy/cmd", {"command_token": token, "vx": 0, "vy": 0, "wz": 0})
post("/api/policy/settings", {"command_token": token, "smooth": 0.2})
```

The token is returned only by start, not by status. Update scripts to retain the start response before deployment. An open browser tab sends commands only for a run that tab started. A tab observing another client's run shows “external control” and disables its command/settings sliders. Reloading the owning page loses its token; stop and start a new run to regain control. Old cached dashboard pages cannot overwrite commands because the server rejects their tokenless requests.

This is command arbitration within the bench tool, not network authentication. The existing bench command-expiry behavior remains in effect. This endpoint is separate from the ROS console challenge/heartbeat protocol.
