import { afterEach, describe, expect, it, vi } from 'vitest';
import { createPlanner, DijkstraPlanner, DStarLitePlanner } from '../src/algorithms';
import { CELL_DYNAMIC, CELL_EMPTY, CELL_STATIC, GridMap } from '../src/core/grid';
import { lineCells } from '../src/core/line';
import type { AlgorithmId, HeuristicType } from '../src/core/types';
import { SimulationEngine } from '../src/simulation/engine';
import { createScenario } from '../src/simulation/scenarios';
import { importFloorplanImage } from '../src/ui/floorplan';

function makeEngine(left: AlgorithmId, right: AlgorithmId, scenarioId: string): SimulationEngine {
  const engine = new SimulationEngine();
  engine.setAlgorithms(left, right);
  engine.loadScenario(createScenario(scenarioId));
  return engine;
}

describe('D* Lite with every heuristic option offered by the UI', () => {
  const options: Array<{ heuristic: HeuristicType; tieBreaking: boolean }> = [
    { heuristic: 'octile', tieBreaking: true },
    { heuristic: 'euclidean', tieBreaking: true },
    { heuristic: 'manhattan', tieBreaking: false },
    { heuristic: 'manhattan', tieBreaking: true },
  ];

  for (const opts of options) {
    it(`stays optimal while replanning (${opts.heuristic}, tieBreaking=${opts.tieBreaking})`, () => {
      const scenario = createScenario('corridor_collapse');
      const grid = scenario.grid.clone();
      const dstar = new DStarLitePlanner();
      dstar.init(grid, scenario.start, scenario.goal, opts);
      dstar.solve();

      let pos = scenario.start;
      for (let tick = 1; tick <= 60 && pos !== scenario.goal; tick++) {
        const path = dstar.getPath();
        if (path.length > 1) pos = path[1];
        const updates = scenario.events
          .filter((ev) => ev.tick === tick)
          .flatMap((ev) => ev.updates.map(([x, y, st]) => [grid.index(x, y), st] as const));
        dstar.onCellsChanged(grid.setCells(updates), pos);

        const oracle = new DijkstraPlanner();
        oracle.init(grid, pos, scenario.goal);
        expect(dstar.getMetrics().pathFound, `tick ${tick}`).toBe(oracle.solve());
        expect(dstar.getMetrics().pathLength).toBeCloseTo(oracle.getMetrics().pathLength, 6);
      }
      expect(pos).toBe(scenario.goal);
    });
  }
});

describe('Metrics shown side by side', () => {
  it('keeps the last replan on screen for both sides when the map does not change', () => {
    const engine = makeEngine('astar', 'dstar_lite', 'u_trap');
    for (let t = 0; t < 15; t++) engine.stepTick();
    const atSeal = engine.getSnapshot().right.metrics;
    engine.stepTick();
    const { left, right } = engine.getSnapshot();
    expect(right.metrics.lastExpandedNodes).toBe(atSeal.lastExpandedNodes);
    expect(right.metrics.lastExpandedNodes).toBeGreaterThan(0);
    expect(right.metrics.replanCount).toBe(left.metrics.replanCount);
  });

  it('does not repeat a failed search while nothing changes', () => {
    for (const id of ['dijkstra', 'astar', 'jps'] as const) {
      const grid = new GridMap(12, 12);
      const wall = Array.from({ length: 12 }, (_, y) => [grid.index(6, y), CELL_STATIC] as const);
      grid.setCells(wall);
      const start = grid.index(1, 1);
      const planner = createPlanner(id);
      planner.init(grid, start, grid.index(10, 10));
      expect(planner.solve()).toBe(false);
      const before = planner.getMetrics().totalExpandedNodes;
      expect(planner.onCellsChanged([], start)).toBe(false);
      expect(planner.getMetrics().totalExpandedNodes).toBe(before);

      // ...but it does search again as soon as a gap opens
      expect(planner.onCellsChanged(grid.setCell(grid.index(6, 5), CELL_EMPTY), start)).toBe(true);
    }
  });

  it('reports only the remaining RRT* path as the agent advances', () => {
    const engine = makeEngine('dstar_lite', 'rrt_star', 'u_trap');
    const before = engine.getSnapshot().right.metrics.pathLength;
    for (let t = 0; t < 10; t++) engine.stepTick();
    const { right, grid } = engine.getSnapshot();
    expect(right.metrics.pathLength).toBeLessThan(before - 5);
    const [x, y] = right.visual.continuousPath!;
    expect(Math.hypot(x - grid.xOf(right.agentPos) - 0.5, y - grid.yOf(right.agentPos) - 0.5)).toBeLessThan(1);
  });
});

describe('Patrolling obstacles', () => {
  it('do not erase walls drawn on their route', () => {
    const engine = makeEngine('astar', 'dstar_lite', 'dynamic_crowd');
    engine.applyUserCellEdit(11, 12, CELL_STATIC);
    for (let t = 0; t < 14; t++) engine.stepTick();
    const { grid } = engine.getSnapshot();
    expect(grid.rawCells[grid.index(11, 12)]).toBe(CELL_STATIC);
  });

  it('do not clear cells another patrol has just entered', () => {
    const scenario = createScenario('dynamic_crowd');
    // b follows directly behind a and is processed first, so a releases what b has claimed
    scenario.patrols = [
      { id: 'b', waypoints: [[10, 5], [30, 5]], size: 1, period: 1 },
      { id: 'a', waypoints: [[11, 5], [31, 5]], size: 1, period: 1 },
    ];
    const engine = new SimulationEngine();
    engine.loadScenario(scenario);
    for (let t = 1; t <= 10; t++) {
      engine.stepTick();
      const { grid } = engine.getSnapshot();
      expect(grid.rawCells[grid.index(10 + t, 5)], `tick ${t}`).toBe(CELL_DYNAMIC);
      expect(grid.rawCells[grid.index(11 + t, 5)], `tick ${t}`).toBe(CELL_DYNAMIC);
    }
  });
});

describe('Drawing and importing', () => {
  it('fills every cell between two pointer events', () => {
    expect(lineCells(3, 2, 3, 6)).toHaveLength(5);
    const line = lineCells(9, 7, 2, 4);
    expect(line[0]).toEqual([9, 7]);
    expect(line[line.length - 1]).toEqual([2, 4]);
    for (let i = 1; i < line.length; i++) {
      const step = Math.max(
        Math.abs(line[i][0] - line[i - 1][0]),
        Math.abs(line[i][1] - line[i - 1][1])
      );
      expect(step).toBe(1);
    }
  });

  afterEach(() => vi.unstubAllGlobals());

  it('imports a floorplan although a closed ImageBitmap reports a size of 0x0', async () => {
    // 48x40 image: black frame, white inside
    const w = 48;
    const h = 40;
    const data = new Uint8ClampedArray(w * h * 4).fill(255);
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        if (x > 1 && x < w - 2 && y > 1 && y < h - 2) continue;
        data.set([0, 0, 0], (y * w + x) * 4);
      }
    }
    const bitmap = {
      width: w,
      height: h,
      close(): void {
        this.width = 0;
        this.height = 0;
      },
    };
    const ctx = { fillRect: () => {}, drawImage: () => {}, getImageData: () => ({ data }) };
    vi.stubGlobal('createImageBitmap', async () => bitmap);
    vi.stubGlobal('document', { createElement: () => ({ getContext: () => ctx }) });

    const { grid, start, goal } = await importFloorplanImage({ name: 'plan.png' } as File, 48);
    expect(grid.isWalkableXY(0, 0)).toBe(false);
    expect(grid.isWalkableXY(24, 20)).toBe(true);
    const planner = new DijkstraPlanner();
    planner.init(grid, start, goal);
    expect(planner.solve()).toBe(true);
  });
});
