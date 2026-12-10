# TRON1 wheel evidence under imposed faults

Two independent executions of the pinned MuJoCo fixture. From 4.000 to 4.250 s of the straight run, turn off left-wheel collision or reduce both wheel/floor friction and apply a fixed 70 N world-X force. The scorer must observe at least 20 samples of the intended condition, not just a scheduled injection. Nominal capture behavior is unchanged.

The articulated producer receives only the same causal sensors and model as the nominal test. The separate scorer compares it unfiltered with a preregistered diagnostic cutoff at 0.15 m/s left/right hypothesis disagreement (above the earlier nominal turn peak of 0.126 m/s). Contact, true pose and slip never choose what it accepts. Off-model points include either lost wheel support or at least 0.08 m/s contact slip. Logs report missed harmful output, conservative loss of good data, common and then accepted errors, and time to the first supported accurate post-fault output. Acceptance alone does not prove recovery.

This is a diagnostic intervention, not real hardware behavior or a safe admission gate. In particular, agreement between wheels need not indicate absolute motion is observed.
