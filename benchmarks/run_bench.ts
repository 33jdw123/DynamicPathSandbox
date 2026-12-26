import { writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { runAllBenchmarks } from '../src/simulation/benchmark';

function main(): void {
  const rows = runAllBenchmarks(false);

  console.log('\n### DynamicPathSandbox Headless Benchmark Results\n');
  console.log(
    '| Scenario | Grid | Algorithm | Init (ms) | Init Exp. | Avg Replan (ms) | Avg Replan Exp. | Total Exp. | Ops / Visits | Remaining Cost |'
  );
  console.log('| :--- | :---: | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |');

  for (const r of rows) {
    console.log(
      `| ${r.scenario} | ${r.gridSize} | ${r.algorithm} | ${r.initialMs.toFixed(3)} | ${r.initialExpanded} | ${r.avgReplanMs.toFixed(3)} | ${r.avgReplanExpanded.toFixed(1)} | ${r.totalExpanded} | ${r.totalHeapOps} | ${Number.isFinite(r.finalPathLen) ? r.finalPathLen.toFixed(2) : 'NO_PATH'} |`
    );
  }

  const csvHeader =
    'scenario,grid,algorithm,initial_ms,initial_expanded,avg_replan_ms,avg_replan_expanded,total_expanded,ops_or_visits,remaining_cost';
  const csvLines = rows.map((r) =>
    [
      `"${r.scenario}"`,
      r.gridSize,
      `"${r.algorithm}"`,
      r.initialMs.toFixed(4),
      r.initialExpanded,
      r.avgReplanMs.toFixed(4),
      r.avgReplanExpanded.toFixed(2),
      r.totalExpanded,
      r.totalHeapOps,
      Number.isFinite(r.finalPathLen) ? r.finalPathLen.toFixed(4) : 'INF',
    ].join(',')
  );

  const outPath = join(process.cwd(), 'benchmarks', 'results.csv');
  writeFileSync(outPath, [csvHeader, ...csvLines].join('\n'), 'utf-8');
  console.log(`\nSaved CSV report to: ${outPath}\n`);
}

main();
