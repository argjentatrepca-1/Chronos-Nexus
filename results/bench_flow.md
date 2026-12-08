
### E3. Resource allocation: exact full-graph min-cost flow vs terminal-reduced SSP vs greedy (all 7 resources summed)

| dataset | terminals (sup/dem) | arcs full graph | arcs reduced | full-graph cost | full ms | reduced SSP cost | reduced ms | greedy cost | greedy ms | SSP gap vs full | greedy gap vs full |
|---|---|---|---|---|---|---|---|---|---|---|---|
| small | 521/59 | 7000 | 472 | 3628 | 0 | 3629 | 2 | 3632 | 1 | 0.000 % | 0.10 % |
| medium | 5179/579 | 140000 | 4632 | 45741 | 21 | 45742 | 15 | 45763 | 10 | 0.000 % | 0.05 % |
| large | 52051/5634 | - | 45072 | - | - | 535213 | 533 | 536611 | 322 | - | 0.26 % |
