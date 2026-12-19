import { describe, expect, it } from 'vitest';
import { DijkstraPlanner, RRTStarPlanner } from '../src/algorithms';
import { CELL_STATIC, GridMap } from '../src/core/grid';
import { BruteForceNN2D, KDTree2D } from '../src/core/kdtree';
import { buildUTrapScenario } from '../src/simulation/scenarios';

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

describe('KDTree2D & Informed RRT* Planner', () => {
  it('matches BruteForceNN2D across 1,000 nearest-neighbor and 500 radius queries on 1,500 points', () => {
    const rng = mulberry32(20261218);
    const kd = new KDTree2D();
    const bf = new BruteForceNN2D();

    for (let i = 0; i < 1500; i++) {
      const x = rng() * 100;
      const y = rng() * 100;
      kd.insert(i, x, y);
      bf.insert(i, x, y);
    }

    for (let q = 0; q < 1000; q++) {
      const qx = rng() * 100;
      const qy = rng() * 100;
      const resKd = kd.nearest(qx, qy)!;
      const resBf = bf.nearest(qx, qy)!;
      expect(resKd.distSq).toBeCloseTo(resBf.distSq, 10);
    }

    const outKd: number[] = [];
    const outBf: number[] = [];
    for (let q = 0; q < 500; q++) {
      const qx = rng() * 100;
      const qy = rng() * 100;
      const r = 2 + rng() * 12;
      kd.radiusSearch(qx, qy, r, outKd);
      bf.radiusSearch(qx, qy, r, outBf);
      outKd.sort((a, b) => a - b);
      outBf.sort((a, b) => a - b);
      expect(outKd).toEqual(outBf);
    }

    // KD-Tree should visit dramatically fewer nodes than brute force
    expect(kd.nodeVisits).toBeLessThan(bf.nodeVisits * 0.15);
  });

  it('finds shorter-or-near-optimal continuous any-angle paths on open/baffled maps and respects dynamic obstacles', () => {
    const scenario = buildUTrapScenario();
    const grid = scenario.grid.clone();

    const dijkstra = new DijkstraPlanner();
    dijkstra.init(grid, scenario.start, scenario.goal);
    dijkstra.solve();

    const rrt = new RRTStarPlanner();
    rrt.init(grid, scenario.start, scenario.goal);
    expect(rrt.solve()).toBe(true);

    const mRrt = rrt.getMetrics();
    const mDij = dijkstra.getMetrics();
    expect(mRrt.pathFound).toBe(true);
    expect(rrt.getVisualState().continuousPath!.length).toBeGreaterThanOrEqual(4);
    expect(rrt.getVisualState().treeEdges!.length).toBeGreaterThan(0);
    // Any-angle continuous path should be within 15% of discrete optimal (or even shorter!)
    expect(mRrt.pathLength).toBeLessThan(mDij.pathLength * 1.15);

    // Trigger dynamic seal and verify RRT* replans around it cleanly
    const updates = scenario.events[0].updates.map(
      ([x, y, st]) => [grid.index(x, y), st] as const
    );
    const changed = grid.setCells(updates);
    expect(rrt.onCellsChanged(changed, scenario.start)).toBe(true);
    expect(rrt.getMetrics().pathFound).toBe(true);
  });

  it('handles boxed-in unsolvable goals safely without hanging', () => {
    const grid = new GridMap(16, 16);
    const start = grid.index(2, 2);
    const goal = grid.index(13, 13);
    for (let dy = -1; dy <= 1; dy++) {
      for (let dx = -1; dx <= 1; dx++) {
        if (dx === 0 && dy === 0) continue;
        grid.setCell(grid.index(13 + dx, 13 + dy), CELL_STATIC);
      }
    }

    const rrt = new RRTStarPlanner();
    rrt.init(grid, start, goal);
    expect(rrt.solve()).toBe(false);
    expect(rrt.getPath()).toEqual([]);
  });
});
