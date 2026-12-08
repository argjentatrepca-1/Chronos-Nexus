#!/bin/bash
# Reproduces the benchmark tables in results/ using the supported CLI benchmarks.
cd "$(dirname "$0")"
mkdir -p results
for b in ${BENCHES:-pareto knap routing flow sched replan scale}; do
  ./chronos bench "$b" > "results/bench_${b}.md" 2>&1
done
