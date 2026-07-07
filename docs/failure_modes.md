# Failure Modes

| Failure | Phase | Planned handling |
| --- | --- | --- |
| Nav2 goal rejected or aborted | 1 | Retry once, then recovery/failed state |
| Dock action failure | 1 | Retry once, then safe mission failure |
| Manipulation action failure | 1 | Retry once, then operator intervention status |
| Dynamic obstacle blocks aisle | 2 | Trigger recovery behavior and log fault timeline |
| Camera dropout during docking | 3 | Stop base command and report degraded/fault health |

