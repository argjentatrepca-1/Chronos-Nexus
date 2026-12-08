
### E1. Route planning: Dijkstra vs A*+ALT (200 random queries, balanced profile)

| dataset | nodes | arcs | ALT build (ms) | Dijkstra nodes/query | A*+ALT nodes/query | node reduction | Dijkstra ms/query | A*+ALT ms/query | speed-up | cost mismatches |
|---|---|---|---|---|---|---|---|---|---|---|
| small | 100 | 1000 | 0 | 68 | 6 | 91.5 % | 0.034 | 0.004 | 7.6x | 0 |
| medium | 1000 | 20000 | 5 | 568 | 57 | 89.9 % | 0.551 | 0.075 | 7.4x | 0 |
| large | 10000 | 200000 | 115 | 5392 | 598 | 88.9 % | 10.516 | 1.473 | 7.1x | 0 |
| extreme | 100000 | 2000000 | 1127 | 40451 | 7701 | 81.0 % | 124.426 | 25.186 | 4.9x | 0 |
