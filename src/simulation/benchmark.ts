import { createPlanner } from '../algorithms';
import { CELL_DYNAMIC, CELL_EMPTY, GridMap } from '../core/grid';
import type { AlgorithmId } from '../core/types';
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

  const patrolState = scenario.patrols.map((p) => ({
    def: p,
    wpIdx: 0,
    x: p.waypoints[0][0],
    y: p.waypoints[0][1],
    occupied: [] as number[],
  }));

  const placePatrol = (ps: (typeof patrolState)[number]): Array<[number, number]> => {
    const out: Array<[number, number]> = [];
    for (const c of ps.occupied) out.push([c, CELL_EMPTY]);
    ps.occupied = [];
    for (let dy = 0; dy < ps.def.size; dy++) {
      for (let dx = 0; dx < ps.def.size; dx++) {
        const cx = ps.x + dx;
        const cy = ps.y + dy;
        if (grid.inBounds(cx, cy)) {
          const idx = grid.index(cx, cy);
          ps.occupied.push(idx);
          out.push([idx, CELL_DYNAMIC]);
        }
      }
    }
    return out;
  };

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

    for (const ps of patrolState) {
      if (tick % ps.def.period !== 0) continue;
      const target = ps.def.waypoints[ps.wpIdx];
      if (ps.x === target[0] && ps.y === target[1]) {
        ps.wpIdx = (ps.wpIdx + 1) % ps.def.waypoints.length;
      }
      const nextWp = ps.def.waypoints[ps.wpIdx];
      ps.x += Math.sign(nextWp[0] - ps.x);
      ps.y += Math.sign(nextWp[1] - ps.y);

      const patrolUpdates = placePatrol(ps).filter(
        ([idx]) => idx !== agentPos && idx !== scenario.goal
      );
      updates.push(...patrolUpdates);
    }

    const changed = updates.length > 0 ? grid.setCells(updates) : [];
    planner.onCellsChanged(changed, agentPos);

    if (changed.length > 0) {
      const m = planner.getMetrics();
      replanEvents++;
      replanMsSum += m.lastReplanMs;
      replanExpandedSum += m.lastExpandedNodes;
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
