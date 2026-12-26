import { CELL_DYNAMIC, CELL_EMPTY, type GridMap } from '../core/grid';
import type { PatrolObstacle } from './scenarios';

interface PatrolUnit {
  def: PatrolObstacle;
  wpIdx: number;
  x: number;
  y: number;
}

/**
 * Moves all patrolling obstacles of a scenario and tracks the cells they occupy.
 * Shared by the interactive engine and the benchmark runner.
 */
export class PatrolSquad {
  private readonly units: PatrolUnit[];
  private claimed: number[] = [];

  constructor(defs: ReadonlyArray<PatrolObstacle>) {
    this.units = defs.map((def) => ({
      def,
      wpIdx: 0,
      x: def.waypoints[0][0],
      y: def.waypoints[0][1],
    }));
  }

  /** Cells currently held by patrols. */
  get occupied(): ReadonlyArray<number> {
    return this.claimed;
  }

  /** Moves every patrol that is due on `tick` and returns the raw cell updates to apply. */
  advance(
    grid: GridMap,
    tick: number,
    isReserved: (idx: number) => boolean
  ): Array<[number, number]> {
    let moved = false;
    for (const p of this.units) {
      if (tick % p.def.period !== 0) continue;
      const target = p.def.waypoints[p.wpIdx];
      if (p.x === target[0] && p.y === target[1]) {
        p.wpIdx = (p.wpIdx + 1) % p.def.waypoints.length;
      }
      const next = p.def.waypoints[p.wpIdx];
      p.x += Math.sign(next[0] - p.x);
      p.y += Math.sign(next[1] - p.y);
      moved = true;
    }
    return moved ? this.place(grid, isReserved) : [];
  }

  /**
   * Releases every held cell before claiming new ones, so a patrol leaving a cell cannot
   * clear one that another patrol has just entered. Cells that already hold a wall or a
   * hand-drawn obstacle are never claimed, and therefore never erased later.
   */
  place(grid: GridMap, isReserved: (idx: number) => boolean): Array<[number, number]> {
    const next = new Map<number, number>();
    for (const idx of this.claimed) {
      if (grid.rawCells[idx] === CELL_DYNAMIC) next.set(idx, CELL_EMPTY);
    }
    this.claimed = [];

    for (const p of this.units) {
      for (let dy = 0; dy < p.def.size; dy++) {
        for (let dx = 0; dx < p.def.size; dx++) {
          const cx = p.x + dx;
          const cy = p.y + dy;
          if (!grid.inBounds(cx, cy)) continue;
          const idx = grid.index(cx, cy);
          if (isReserved(idx)) continue;
          if ((next.get(idx) ?? grid.rawCells[idx]) !== CELL_EMPTY) continue;
          next.set(idx, CELL_DYNAMIC);
          this.claimed.push(idx);
        }
      }
    }

    return [...next].filter(([idx, state]) => grid.rawCells[idx] !== state);
  }
}
