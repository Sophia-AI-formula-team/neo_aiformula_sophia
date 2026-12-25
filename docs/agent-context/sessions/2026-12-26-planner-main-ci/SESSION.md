# Agent session: 2026-12-26-planner-main-ci

Input handoff: 2026-11-06-planner-a4-identity-039

## Objective and scope

Repair the main branch integration and GNSS CI failures. Preserve timing limits, guard conditions, existing vehicle wiring and the 0.4.5 detour profile. No deployment, driving or release.

## Input handoff

Planner reviewed AGENT_CONTEXT, STATUS, the handoff protocol, A4 task and receipt 039, and experimental import receipt 036. The current CI task supersedes the old task scope. The A4 model is unchanged.

## Source and working tree

Clean worktree at 2031b9610c098d38b3e5fa80029b3d5344607017 on fix/main-ci-20261226 before edits. Windows Python 3.13.13, pytest 8.4.2, NumPy 2.4.4, OpenCV 4.13.0, PyYAML 6.0.3. No dependencies installed.

## Work performed

2026-12-26 JST. See [diagnosis](evidence/diagnosis.md) for the original failures. Separate the two traffic policies, register the race profile and preserve measured turns on fully trusted loops. Collect prior cyclic garbage before the GNSS teach fixture begins, leaving automatic collection and the wall clock active throughout the trajectory.

## Evidence and result

[Offline commands and results](evidence/checks.md) cover targeted and broader tests, including failed attempts. Partial pending Linux and native ROS checks.

## Risks and blockers

The hosted GNSS timeout was intermittent. Local data does not establish a unique cause. No ROS 2 build, real DDS or vehicle validation was performed locally. The planner does not authorize the race profile on a vehicle.

## Next agent actions

Check both workflows on the exact proposed commit. Inspect the first failing frame if any check rejects it. Preserve the original 40 ms budget, raw data and all assertions. Recheck main after a reviewed merge.
