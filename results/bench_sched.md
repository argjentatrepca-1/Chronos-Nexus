
### E5. Mission scheduling pipeline ablation (small dataset, full simulation)

| pipeline | exact plan objective | surrogate greedy -> GA -> LS | on-time | late | lost | unserved | mission success | score | sched ms | total ms | candidates evaluated |
|---|---|---|---|---|---|---|---|---|---|---|---|
| random | 35879 | 39621 -> 39621 -> 25832 | 261 | 12 | 7 | 12 | 0.9214 | 894.9 | 7 | 49 | 22589 |
| greedy | 36410 | 39621 -> 39621 -> 39621 | 255 | 14 | 11 | 14 | 0.8667 | 876.9 | 6 | 77 | 19032 |
| ls | 36284 | 39621 -> 39621 -> 40132 | 253 | 11 | 9 | 18 | 0.8609 | 875.0 | 25 | 77 | 35233 |
| ga | 36691 | 39621 -> 39937 -> 39937 | 265 | 13 | 10 | 12 | 0.8938 | 885.8 | 281 | 334 | 19166 |
| hybrid | 36544 | 39621 -> 39937 -> 40084 | 259 | 17 | 4 | 20 | 0.8227 | 863.8 | 322 | 382 | 36897 |

### E5. Mission scheduling pipeline ablation (medium dataset, full simulation)

| pipeline | exact plan objective | surrogate greedy -> GA -> LS | on-time | late | lost | unserved | mission success | score | sched ms | total ms | candidates evaluated |
|---|---|---|---|---|---|---|---|---|---|---|---|
| random | 564163 | 606906 -> 606906 -> 457383 | 2515 | 102 | 92 | 64 | 0.8678 | 878.5 | 307 | 887 | 175413 |
| greedy | 573342 | 606906 -> 606906 -> 606906 | 2529 | 81 | 90 | 79 | 0.8665 | 878.4 | 195 | 593 | 161469 |
| ls | 578488 | 606906 -> 606906 -> 613254 | 2552 | 75 | 85 | 69 | 0.8768 | 882.2 | 377 | 846 | 370810 |
| ga | 572754 | 606906 -> 607177 -> 607177 | 2538 | 73 | 91 | 78 | 0.8633 | 876.7 | 2225 | 2636 | 156243 |
| hybrid | 576002 | 606906 -> 607177 -> 612622 | 2540 | 71 | 92 | 68 | 0.8713 | 879.4 | 2498 | 2984 | 364088 |
