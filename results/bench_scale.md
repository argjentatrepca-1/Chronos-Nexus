
### E7. End-to-end scalability (A*+ALT, incremental, meta-optimizer)

| dataset | planets | routes | missions (given/total) | ships | plan ms | total ms | peak MB | nodes explored | states | score | survival | mission success | events | avg re-plan ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| small | 100 | 500 | 50/300 | 70 | 427 | 445 | 8 | 14904 | 2198343 | 863.9 | 0.9997 | 0.8227 | 14 | 0.535 |
| medium | 1000 | 10000 | 500/2789 | 700 | 4760 | 5603 | 14 | 292208 | 16500938 | 879.7 | 0.9990 | 0.8713 | 40 | 11.038 |
| large | 10000 | 100000 | 5000/32429 | 7000 | 19872 | 55562 | 89 | 17102511 | 47459 | 865.7 | 0.9992 | 0.8590 | 120 | 94.277 |

### E7. End-to-end scalability (baseline: plain Dijkstra)

| dataset | planets | routes | missions (given/total) | ships | plan ms | total ms | peak MB | nodes explored | states | score | survival | mission success | events | avg re-plan ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| small | 100 | 500 | 50/300 | 70 | 415 | 425 | 89 | 32559 | 2198343 | 863.9 | 0.9997 | 0.8227 | 14 | 0.356 |
| medium | 1000 | 10000 | 500/2789 | 700 | 3519 | 4233 | 89 | 1106141 | 16500938 | 879.9 | 0.9990 | 0.8713 | 40 | 7.795 |
| large | 10000 | 100000 | 5000/30648 | 7000 | 65937 | 131427 | 96 | 64315892 | 47456 | 857.4 | 0.9989 | 0.8720 | 120 | 238.236 |
