# Agent task harness

Run the real client inside the sourced Pi ROS workspace, from the shared checkout. It participates in console heartbeat ownership. The selected robot policy is supplied by executor launch configuration. The policy-id argument records its identity.

~~~sh
python3 executor/card_runner.py cards/desk_aruco.yaml --policy-id trial6 --log episodes/real_01.jsonl --planner python3 executor/planner_reply.py /tmp/duck-planner
~~~

The planner hook writes a uniquely named request JSON. Claude writes the matching response JSON with a primitive object or a resume state, plus a tokens count. The request expires after 25 seconds. Card recovery budgets, fresh-tag guards, episode deadlines and runtime faults constrain execution.

Each episode uses an exclusively created JSONL file and flushes each event to disk. Events include evaluated arguments, observations, results, decisions, planner usage and outcome. Token counts are supplied by the planner adapter. A CLI timeout counts as an attempted planner call.

## Sim practice

Use the training Python environment with OpenCV and MuJoCo rendering available. The server runs one episode at a time on localhost. The task flag must match the policy's training environment. ONNX inference additionally needs onnxruntime and matching joint metadata.

~~~sh
python3 executor/practice.py serve /path/to/model.pt --out episodes --task Mjlab-Velocity-Flat-MickeyDuck-HD1910-tether-bench --device cpu
python3 executor/practice.py observe
python3 executor/practice.py step '{"name":"turn","args":{"angle":0.3}}'
python3 executor/practice.py finish
~~~

Test split disables reset. Practice reset draws a new seeded robot start and tag pose. Practice seeds are 0–999 (default 0); held-out test seeds are 10000 or greater (default 10000). Tag position varies over x=0.35–0.65 m and y=±0.25 m, with yaw=±30°. Scoring uses the actual simulated tag plane and normal. Layouts are logged as evaluation metadata, never included in planner observations. Lighting and distractor randomization remain pending. The sim adapter supports stand, walk, turn, look, home and stop. Other primitives return a rejection.

Sim task scoring observes simulator truth privately and checks distance, lateral and heading errors, two seconds of stillness, falls, contact and desk boundaries. Sensor observations given to the planner contain no truth fields. The still_s observation is an encoder/gyro proxy, with its source explicitly labelled. Real task completion requires independent scoring before being reported as benchmark success.

## Card candidates and reports

~~~sh
python3 executor/compile_card.py cards/desk_aruco.yaml episodes candidate.yaml
python3 executor/bench_report.py episodes
python3 -m unittest discover -s executor/tests -v
~~~

Compilation requires three distinct scored practice successes. It preserves task-relative formulas and estimates median walk/turn factors from recorded actions and observed responses. The output is marked for review.

Practice uses the selected environment's tether model. The wrapper's additional cable force is disabled unless `--extra-tether` is supplied. Manual practice currently records primitive turns but does not measure the external planner's calls or tokens; do not use those zero counters as a benchmark of planner cost. Candidate compilation requires all three successes to use the same policy.

Reports include completed test episodes, grouped by mode, condition and policy. Practice and incomplete logs are excluded. Card completion and independently scored success have separate counts. A full three-condition 50-seed benchmark and physical task run remain to be performed.

## Matched benchmark runs

`run_bench.py` runs the same held-out layouts under all three conditions, using a fresh seeded simulation for each episode. It requires a new output directory and writes one JSONL per seed/condition plus a run manifest and report. Checkpoint loading and reset are excluded from episode duration. The planner command reads a JSON request on stdin and writes one JSON reply to stdout. Planner-only requests include the task and primitive API, but no task-card states or learned card constants. A reply `{"done": true, "tokens": 123}` requests completion; only the independent scorer can label success.

~~~sh
python3 executor/run_bench.py /path/to/model.pt --out episodes/test_run --n 50 --seed-start 10000 --planner python3 executor/planner_reply.py /tmp/duck-benchmark-planner
python3 executor/bench_report.py episodes/test_run --format markdown
~~~

For a short infrastructure check, use a separate output directory and an explicitly named smoke card, or `--conditions card-only --n 1 --max-steps 1`. Such reduced-budget runs are not the full benchmark. Automated planner conditions require a functioning planner adapter or an agent answering the mailbox; the driver does not invent planner decisions when no adapter is provided. Each reply has 30 wall seconds by default; an agent answering the mailbox needs `--planner-timeout 300` and the same value in `planner_reply.py --timeout`. Simulated task time does not advance while the planner thinks.

Sim and real turns integrate signed wrapped IMU yaw, command clip(2 × remaining error, ±0.5 rad/s), stop within 0.04 rad, and time out after 2 + 4 × abs(angle) seconds. The real runtime additionally ramps down and settles; the simulation adapter stops its command immediately. k_turn is realized/commanded yaw of a closed-loop primitive, not an open-loop motor gain.
