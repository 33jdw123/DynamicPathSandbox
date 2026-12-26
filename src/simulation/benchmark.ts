import { createPlanner } from '../algorithms';
import { CELL_DYNAMIC, GridMap } from '../core/grid';
import type { AlgorithmId } from '../core/types';
import { PatrolSquad } from './patrols';
import {
  buildCorridorCollapseScenario,
  buildDynamicCrowdScenario,
  buildFloorplanScenario,
  buildUTrapScenario,
  type ScenarioDefinition,
} from './scenarios';

export interface BenchRow {
  scenario: string;
  gridSize: string;
  algorithmId: AlgorithmId;
  algorithm: string;
  initialMs: number;
  initialExpanded: number;
  avgReplanMs: number;
  avgReplanExpanded: number;
  totalExpanded: number;
  totalHeapOps: number;
  /** Path still ahead of the agent when the run stops, not the whole trip */
  finalPathLen: number;
}

export function buildOpenDynamicScenario(): ScenarioDefinition {
  const grid = new GridMap(100, 100);
  const start = grid.index(5, 50);
  const goal = grid.index(94, 50);
  const wallUpdates: Array<[number, number, number]> = [];
  for (let y = 30; y <= 70; y++) {
    wallUpdates.push([50, y, CELL_DYNAMIC]);
  }
  return {
    id: 'open_100x100',
    name: 'Open 100×100 Mid-Wall Drop',
    description: '100×100 open arena with a sudden 40-cell wall dropped ahead of agent',
    grid,
    start,
    goal,
    patrols: [],
    events: [{ tick: 25, label: 'Drop wall', updates: wallUpdates }],
  };
}

export function runScenarioBenchmark(
  buildFn: () => ScenarioDefinition,
  algoId: AlgorithmId,
  maxTicks = 45
): BenchRow {
  const scenario = buildFn();
  const grid = scenario.grid;
  const planner = createPlanner(algoId);

  planner.init(grid, scenario.start, scenario.goal, {
    heuristic: 'octile',
    tieBreaking: false,
  });
  planner.solve();

  const initMetrics = planner.getMetrics();
  const initialMs = initMetrics.lastReplanMs;
  const initialExpanded = initMetrics.lastExpandedNodes;

  const patrols = new PatrolSquad(scenario.patrols);

  let agentPos = scenario.start;
  let replanEvents = 0;
  let replanMsSum = 0;
  let replanExpandedSum = 0;

  for (let tick = 1; tick <= maxTicks; tick++) {
    const curPath = planner.getPath();
    if (curPath.length > 1 && agentPos !== scenario.goal) {
      agentPos = curPath[1];
    }

    const updates: Array<[number, number]> = [];

    for (const ev of scenario.events) {
      if (ev.tick === tick) {
        for (const [x, y, st] of ev.updates) {
          const idx = grid.index(x, y);
          if (idx !== agentPos && idx !== scenario.goal) {
            updates.push([idx, st]);
          }
        }
      }
    }

    const changed = grid.setCells(updates);
    changed.push(
      ...grid.setCells(
        patrols.advance(grid, tick, (idx) => idx === agentPos || idx === scenario.goal)
      )
    );
    const replansBefore = planner.getMetrics().replanCount;
    planner.onCellsChanged(changed, agentPos);

    if (changed.length > 0) {
      const m = planner.getMetrics();
      replanEvents++;
      // RRT* may keep its path untouched, in which case this change cost nothing
      if (m.replanCount !== replansBefore) {
        replanMsSum += m.lastReplanMs;
        replanExpandedSum += m.lastExpandedNodes;
      }
    }

    if (agentPos === scenario.goal) break;
  }

  const finalMetrics = planner.getMetrics();
  return {
    scenario: scenario.name,
    gridSize: `${grid.width}×${grid.height}`,
    algorithmId: algoId,
    algorithm: planner.name,
    initialMs,
    initialExpanded,
    avgReplanMs: replanEvents > 0 ? replanMsSum / replanEvents : 0,
    avgReplanExpanded: replanEvents > 0 ? replanExpandedSum / replanEvents : 0,
    totalExpanded: finalMetrics.totalExpandedNodes,
    totalHeapOps: finalMetrics.totalHeapOps,
    finalPathLen: finalMetrics.pathLength,
  };
}

/**
 * Pure benchmark runner usable in both Node CLI (`npm run bench`) and live browser modal!
 */
export function runAllBenchmarks(compactForBrowser = false): BenchRow[] {
  const algorithms: AlgorithmId[] = [
    'dijkstra',
    'astar',
    'jps',
    'dstar_lite',
    'rrt_star',
  ];

  const suites: Array<() => ScenarioDefinition> = compactForBrowser
    ? [
        buildUTrapScenario,
        buildCorridorCollapseScenario,
        buildDynamicCrowdScenario,
        () => buildFloorplanScenario(1.5),
      ]
    : [
        buildOpenDynamicScenario,
        buildUTrapScenario,
        buildCorridorCollapseScenario,
        buildDynamicCrowdScenario,
        () => buildFloorplanScenario(2.6),
      ];

  // Warmup
  runScenarioBenchmark(buildUTrapScenario, 'dstar_lite', 16);

  const rows: BenchRow[] = [];
  for (const suite of suites) {
    for (const algo of algorithms) {
      rows.push(runScenarioBenchmark(suite, algo, compactForBrowser ? 35 : 45));
    }
  }
  return rows;
}
