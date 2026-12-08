
### E6. Dynamic re-planning: incremental vs full re-plan (small dataset, 14 events)

| strategy | events | avg re-plan ms | max-event ms | total re-plan ms | invalidated | unchanged (cum.) | on-time | mission success | survival | score |
|---|---|---|---|---|---|---|---|---|---|---|
| incremental (dependency index + MCMF repair) | 14 | 0.525 | - | 7.4 | 2 | 685 | 259 | 0.8227 | 0.9997 | 863.8 |
| full re-plan after each event | 14 | 174.131 | - | 2437.8 | 3631 | 353 | 738 | 0.6500 | 1.0000 | 799.6 |

### E6. Dynamic re-planning: incremental vs full re-plan (medium dataset, 40 events)

| strategy | events | avg re-plan ms | max-event ms | total re-plan ms | invalidated | unchanged (cum.) | on-time | mission success | survival | score |
|---|---|---|---|---|---|---|---|---|---|---|
| incremental (dependency index + MCMF repair) | 40 | 4.850 | - | 194.0 | 6 | 17618 | 2540 | 0.8713 | 0.9990 | 879.4 |
| full re-plan after each event | 40 | 1142.715 | - | 45708.6 | 125575 | 15139 | 8661 | 0.6852 | 0.9997 | 792.3 |
