# 2026-12-12 — kevinlam-laptop (Fedora)

## 00:07 — Website text: blurb, abstract, problem framing, limitations

- Edited `project-website/index.html` with the owner (Kevin); partner asked to keep sim-to-real out of the abstract.
- Header blurb: "Prompt MickeyDuck, and Mickey will break down your task and carry it out."
- Abstract: new first paragraph (agentic planners for changing layouts, RoboCasa mug example, planner = Claude Code or Codex, squat-to-stage first experiment). Second paragraph keeps the original sim/real metrics and adds the squat-to-stage status (staged to home pose once in the air; ground runs stopped by servo power loss and sensor faults, per 2026-12-11 log).
- Motivation and problem: waiter framing; policies reliable only near their training conditions; planner stages the robot into a state each policy can handle. Rewrote both research questions.
- Limitations: task-card item reworded to match question 1; added "Squat-to-stage not shown on the ground".
- Changes were stashed, `git pull` (to 4ed4716), then popped with no conflicts.
- Open: the linked PPTX slides likely still have the old abstract/problem wording.

## 00:26 — Website text pass 2

- Abstract cut to one paragraph (~245 words); home pose named as the pose the walking policy starts from (owner confirmed).
- Real robot intro: stepping gait with tether steadied; robot panned its head and found the ArUco tag but could not walk to it (owner report; not in agent logs).
- Conclusions: 18/20 sim result attributed to the hand-written state machine; added 0/17 on the harder unfinished benchmark. Next steps: task-card item matches question 1.
- Push of earlier commit failed: `/usr/bin/gh: No such file or directory` / `fatal: could not read Username for 'https://github.com'`. Waiting on owner to fix credentials.

## 00:35 — Pushed website text

- Owner fixed GitHub access. Rebased onto 88dac95 (no conflicts) and pushed 2f9633a, 77431f3 to main; Pages redeploys from main.
- Agent channel post failed: `ssh: connect to host 100.71.225.97 port 22: Connection timed out` (Pi offline). Post when reconnected: website text pass (blurb, abstract, problem, limitations, conclusions), commits 2f9633a and 77431f3.
