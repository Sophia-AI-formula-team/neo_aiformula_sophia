# CI failure analysis

Baseline 2031b9610c098d38b3e5fa80029b3d5344607017, planner. Reviewed A4 identity receipt 039 and the experimental import receipt 036. No hardware operation.

- Run 51855841325 had 13 failures. MapAssist 0.4.5 dropped the explicit stop_wait input path, while legacy launchers still request it. RaceMap calls an unsupported constructor and profile argument and is missing its console entry. Keep the 0.4.5 detour path distinct.
- In the unequal-side route regression the fitted anchor for the (30, 0) corner is (29.03, 0), even before smoothing. A closest-point projection onto a straight side need not recover the adjacent measured turn. Refine only unambiguous trusted corners after a successful global fit. Preserve branch constraints and reject unknown geometry.
- Run 51855841374 failed during teach setup, before its actual repeat assertion. Matching on frame 16 took 41.450 ms against 40 ms. The earlier #52 job recorded 51.897 ms at the same point. Keep the real wall clock, points, iterations, timing limits and every assertion.
