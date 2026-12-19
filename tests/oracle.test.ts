import { describe, expect, it } from 'vitest';
import {
  AStarPlanner,
  DijkstraPlanner,
  DStarLitePlanner,
  JPSPlanner,
} from '../src/algorithms';
import { CELL_DYNAMIC, CELL_EMPTY, CELL_STATIC, GridMap } from '../src/core/grid';
import {
  buildFloorplanScenario,
  buildUTrapScenario,
} from '../src/simulation/scenarios';

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function generateRandomGrid(
  w: number,
  h: number,
  obstacleRatio: number,
  rng: () => number
): { grid: GridMap; start: number; goal: number } {
  const grid = new GridMap(w, h);
  const updates: Array<[number, number]> = [];
  for (let i = 0; i < grid.size; i++) {
    if (rng() < obstacleRatio) {
      updates.push([i, CELL_STATIC]);
    }
  }
  grid.setCells(updates);

  const start = grid.index(1, 1);
  const goal = grid.index(w - 2, h - 2);
  grid.setCells([
    [start, CELL_EMPTY],
    [goal, CELL_EMPTY],
  ]);
  return { grid, start, goal };
}

describe('Pathfinding Oracle Verification (vs. Dijkstra)', () => {
  it('matches Dijkstra optimal cost across 100 random 50x50 static maps for A*, JPS, and D* Lite', () => {
    const rng = mulberry32(424242);

    for (let trial = 0; trial < 100; trial++) {
      const ratio = 0.15 + rng() * 0.2; // 15% - 35% obstacles
      const { grid, start, goal } = generateRandomGrid(50, 50, ratio, rng);

      const dijkstra = new DijkstraPlanner();
      dijkstra.init(grid, start, goal);
      const expectedFound = dijkstra.solve();
      const expectedCost = expectedFound
        ? grid.computePathCost(dijkstra.getPath())
        : Infinity;

      for (const planner of [
        new AStarPlanner('astar'),
        new JPSPlanner(),
        new DStarLitePlanner(),
      ]) {
        planner.init(grid, start, goal, { heuristic: 'octile', tieBreaking: false });
        const found = planner.solve();
        expect(found, `trial ${trial} (${planner.id}) pathFound mismatch`).toBe(
          expectedFound
        );

        if (expectedFound) {
          const path = planner.getPath();
          expect(path[0]).toBe(start);
          expect(path[path.length - 1]).toBe(goal);
          const actualCost = grid.computePathCost(path);
          expect(
            Math.abs(actualCost - expectedCost),
            `trial ${trial} (${planner.id}) cost=${actualCost} expected=${expectedCost}`
          ).toBeLessThan(1e-6);
        }
      }
    }
  });

  it('matches fresh Dijkstra oracle at every dynamic replan step for D* Lite and JPS', () => {
    const rng = mulberry32(987654);

    for (let mapIdx = 0; mapIdx < 15; mapIdx++) {
      const { grid, start, goal } = generateRandomGrid(36, 36, 0.22, rng);

      const dstar = new DStarLitePlanner();
      const jps = new JPSPlanner();
      dstar.init(grid, start, goal, { heuristic: 'octile', tieBreaking: false });
      jps.init(grid, start, goal, { heuristic: 'octile', tieBreaking: false });
      dstar.solve();
      jps.solve();

      let agentPos = start;

      for (let tick = 0; tick < 30; tick++) {
        const curPath = dstar.getPath();
        if (curPath.length > 1 && agentPos !== goal) {
          agentPos = curPath[1];
        }

        let changed: number[] = [];
        if (tick % 3 === 0) {
          // Mutate 1-5 cells ahead of agent (both adding and removing obstacles)
          const numMutations = 1 + Math.floor(rng() * 5);
          const updates: Array<[number, number]> = [];
          for (let m = 0; m < numMutations; m++) {
            const mx = Math.floor(rng() * grid.width);
            const my = Math.floor(rng() * grid.height);
            const idx = grid.index(mx, my);
            if (idx === agentPos || idx === goal) continue;
            const nextState = grid.isRawObstacle(idx) ? CELL_EMPTY : CELL_DYNAMIC;
            updates.push([idx, nextState]);
          }
          changed = grid.setCells(updates);
        }

        const dstarFound = dstar.onCellsChanged(changed, agentPos);
        const jpsFound = jps.onCellsChanged(changed, agentPos);

        // Fresh Dijkstra truth oracle on current map & agentPos
        const oracle = new DijkstraPlanner();
        oracle.init(grid, agentPos, goal);
        const oracleFound = oracle.solve();
        const oracleCost = oracleFound
          ? grid.computePathCost(oracle.getPath())
          : Infinity;

        expect(dstarFound, `map ${mapIdx} tick ${tick} D* Lite found mismatch`).toBe(
          oracleFound
        );
        expect(jpsFound, `map ${mapIdx} tick ${tick} JPS found mismatch`).toBe(
          oracleFound
        );

        if (oracleFound) {
          const dCost = grid.computePathCost(dstar.getPath());
          const jCost = grid.computePathCost(jps.getPath());
          expect(
            Math.abs(dCost - oracleCost),
            `map ${mapIdx} tick ${tick} D* Lite cost ${dCost} vs oracle ${oracleCost}`
          ).toBeLessThan(1e-6);
          expect(
            Math.abs(jCost - oracleCost),
            `map ${mapIdx} tick ${tick} JPS cost ${jCost} vs oracle ${oracleCost}`
          ).toBeLessThan(1e-6);
        }

        if (agentPos === goal) break;
      }
    }
  });

  it('handles extreme boundary cases safely without infinite loops', () => {
    const grid = new GridMap(15, 15);
    const start = grid.index(2, 2);
    const goal = grid.index(12, 12);

    // 1. Start === Goal
    for (const planner of [
      new DijkstraPlanner(),
      new AStarPlanner('astar'),
      new JPSPlanner(),
      new DStarLitePlanner(),
    ]) {
      planner.init(grid, start, start);
      expect(planner.solve()).toBe(true);
      expect(planner.getPath()).toEqual([start]);
      expect(grid.computePathCost(planner.getPath())).toBe(0);
    }

    // 2. Goal completely walled off -> NO_PATH
    const wallRing: Array<[number, number]> = [];
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        if (dx === 0 && dy === 0) continue;
        wallRing.push([grid.index(12 + dx, 12 + dy), CELL_STATIC]);
      }
    }
    grid.setCells(wallRing);

    const dstar = new DStarLitePlanner();
    dstar.init(grid, start, goal);
    expect(dstar.solve()).toBe(false);
    expect(dstar.getPath()).toEqual([]);

    // 3. Open one cell in wall ring -> D* Lite dynamically recovers a valid path!
    const changed = grid.setCell(grid.index(11, 12), CELL_EMPTY);
    expect(dstar.onCellsChanged(changed, start)).toBe(true);
    const oracle = new DijkstraPlanner();
    oracle.init(grid, start, goal);
    oracle.solve();
    expect(
      Math.abs(grid.computePathCost(dstar.getPath()) - grid.computePathCost(oracle.getPath()))
    ).toBeLessThan(1e-6);

    // 4. Trap agent mid-flight by completely boxing it in
    const trapRing: Array<[number, number]> = [];
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        if (dx === 0 && dy === 0) continue;
        trapRing.push([grid.index(2 + dx, 2 + dy), CELL_DYNAMIC]);
      }
    }
    const trapChanged = grid.setCells(trapRing);
    expect(dstar.onCellsChanged(trapChanged, start)).toBe(false);
    expect(dstar.getPath()).toEqual([]);
  });

  it('preserves optimality on U-Trap seal and drastically reduces replan expansions on large floorplan', () => {
    // 1. U-Trap sudden seal: verify strict path cost equivalence and lower total expansions
    const uTrap = buildUTrapScenario();
    const gridA = uTrap.grid.clone();
    const gridD = uTrap.grid.clone();

    const astar = new AStarPlanner('astar');
    const dstar = new DStarLitePlanner();

    astar.init(gridA, uTrap.start, uTrap.goal);
    dstar.init(gridD, uTrap.start, uTrap.goal);
    astar.solve();
    dstar.solve();

    let pos = uTrap.start;
    for (let tick = 1; tick <= 15; tick++) {
      const path = dstar.getPath();
      if (path.length > 1) pos = path[1];

      if (tick === 15) {
        const updates = uTrap.events[0].updates.map(
          ([x, y, st]) => [gridA.index(x, y), st] as const
        );
        const chA = gridA.setCells(updates);
        const chD = gridD.setCells(updates);
        expect(astar.onCellsChanged(chA, pos)).toBe(true);
        expect(dstar.onCellsChanged(chD, pos)).toBe(true);
      } else {
        astar.onCellsChanged([], pos);
        dstar.onCellsChanged([], pos);
      }
    }

    const mA = astar.getMetrics();
    const mD = dstar.getMetrics();
    expect(Math.abs(mA.pathLength - mD.pathLength)).toBeLessThan(1e-6);
    expect(mD.totalExpandedNodes).toBeLessThan(mA.totalExpandedNodes);

    // 2. Large architectural floorplan with localized dynamic disturbance:
    // D* Lite repairs locally without recomputing the entire building.
    const fp = buildFloorplanScenario(2);
    const fpA = fp.grid.clone();
    const fpD = fp.grid.clone();
    const fpAStar = new AStarPlanner('astar');
    const fpDStar = new DStarLitePlanner();
    fpAStar.init(fpA, fp.start, fp.goal);
    fpDStar.init(fpD, fp.start, fp.goal);
    fpAStar.solve();
    fpDStar.solve();

    let fpPos = fp.start;
    for (let t = 1; t <= 12; t++) {
      const p = fpDStar.getPath();
      if (p.length > 1) fpPos = p[1];
      // Add a small localized obstacle off to the side of the corridor every 3 ticks
      const changedA =
        t % 3 === 0 ? fpA.setCell(fpA.index(20 + t * 2, 24), CELL_DYNAMIC) : [];
      const changedD =
        t % 3 === 0 ? fpD.setCell(fpD.index(20 + t * 2, 24), CELL_DYNAMIC) : [];
      expect(fpAStar.onCellsChanged(changedA, fpPos)).toBe(true);
      expect(fpDStar.onCellsChanged(changedD, fpPos)).toBe(true);
    }

    const fmA = fpAStar.getMetrics();
    const fmD = fpDStar.getMetrics();
    expect(Math.abs(fmA.pathLength - fmD.pathLength)).toBeLessThan(1e-6);
    expect(fmD.lastExpandedNodes).toBeLessThan(fmA.lastExpandedNodes * 0.25);
    expect(fmD.totalExpandedNodes).toBeLessThan(fmA.totalExpandedNodes * 0.5);
  });
});
