import type { GridMap } from '../core/grid';
import { IndexedMinHeap } from '../core/heap';
import { getHeuristicFn, SQRT2, type HeuristicFn } from '../core/heuristics';
import {
  VIS_HISTORY,
  VIS_OPEN,
  VIS_RECENT,
  VIS_UNVISITED,
  type AlgorithmId,
  type IPathPlanner,
  type PlannerMetrics,
  type PlannerOptions,
  type PlannerVisualState,
} from '../core/types';
import { computeEuclideanPathLength, smoothPath } from './smoothing';

const EPS = 1e-12;

/**
 * Jump Point Search (JPS) strictly adhering to the 8-connected no-corner-cutting rule.
 * Prunes symmetric paths and only inserts canonical jump points into the Open heap.
 */
export class JPSPlanner implements IPathPlanner {
  readonly id: AlgorithmId = 'jps';
  readonly name = 'JPS (Jump Point Search)';

  private grid!: GridMap;
  private start = -1;
  private goal = -1;
  private goalX = 0;
  private goalY = 0;
  private options: PlannerOptions = { heuristic: 'octile', tieBreaking: false };
  private hFn: HeuristicFn = getHeuristicFn('octile', false);

  private g!: Float64Array;
  private f!: Float64Array;
  private parent!: Int32Array;
  private closed!: Uint8Array;
  private cellStates!: Uint8Array;
  private open!: IndexedMinHeap;

  // Pre-allocated direction scratchpad (max 8 directions)
  private readonly dirDx = new Int8Array(8);
  private readonly dirDy = new Int8Array(8);

  private path: number[] = [];
  private smoothedPath: number[] = [];
  private finished = true;
  private pathFound = false;

  // Metrics
  private lastReplanMs = 0;
  private totalPlanMs = 0;
  private lastExpandedNodes = 0;
  private totalExpandedNodes = 0;
  private lastHeapOps = 0;
  private totalHeapOps = 0;
  private replanCount = 0;
  private roundStartOps = 0;
  private roundExpanded = 0;
  private roundElapsedMs = 0;

  init(grid: GridMap, start: number, goal: number, options?: PlannerOptions): void {
    this.grid = grid;
    this.start = start;
    this.goal = goal;
    this.goalX = grid.xOf(goal);
    this.goalY = grid.yOf(goal);
    this.options = {
      heuristic: options?.heuristic ?? 'octile',
      tieBreaking: options?.tieBreaking ?? false,
    };
    this.hFn = getHeuristicFn(this.options.heuristic, this.options.tieBreaking);

    const n = grid.size;
    this.g = new Float64Array(n);
    this.f = new Float64Array(n);
    this.parent = new Int32Array(n);
    this.closed = new Uint8Array(n);
    this.cellStates = new Uint8Array(n);
    this.open = new IndexedMinHeap(n, (a, b) => {
      const df = this.f[a] - this.f[b];
      if (Math.abs(df) > EPS) return df;
      const dg = this.g[b] - this.g[a];
      if (Math.abs(dg) > EPS) return dg;
      return a - b;
    });

    this.lastReplanMs = 0;
    this.totalPlanMs = 0;
    this.lastExpandedNodes = 0;
    this.totalExpandedNodes = 0;
    this.lastHeapOps = 0;
    this.totalHeapOps = 0;
    this.replanCount = 0;

    this.prepareSearchRound(false);
  }

  private prepareSearchRound(preserveHistory: boolean): void {
    this.g.fill(Infinity);
    this.f.fill(Infinity);
    this.parent.fill(-1);
    this.closed.fill(0);
    this.open.clear();
    this.path = [];
    this.smoothedPath = [];
    this.pathFound = false;

    if (preserveHistory) {
      const states = this.cellStates;
      for (let i = 0; i < states.length; i++) {
        if (states[i] === VIS_RECENT || states[i] === VIS_OPEN) {
          states[i] = VIS_HISTORY;
        }
      }
    } else {
      this.cellStates.fill(VIS_UNVISITED);
    }

    this.roundStartOps = this.open.ops;
    this.roundExpanded = 0;
    this.roundElapsedMs = 0;

    if (!this.grid.isWalkable(this.start) || !this.grid.isWalkable(this.goal)) {
      this.finished = true;
      this.finalizeRound();
      return;
    }

    this.g[this.start] = 0;
    this.f[this.start] = this.heuristic(this.start);
    this.open.pushOrUpdate(this.start);
    this.cellStates[this.start] = VIS_OPEN;
    this.finished = false;
  }

  private heuristic(idx: number): number {
    return this.hFn(this.grid.xOf(idx), this.grid.yOf(idx), this.goalX, this.goalY);
  }

  step(maxExpansions = 1): boolean {
    if (this.finished) return true;

    const t0 = performance.now();
    let count = 0;

    while (count < maxExpansions && this.open.size > 0) {
      const u = this.open.pop();
      if (this.closed[u]) continue;

      this.closed[u] = 1;
      this.cellStates[u] = VIS_RECENT;
      this.roundExpanded++;
      count++;

      if (u === this.goal) {
        this.pathFound = true;
        this.finished = true;
        this.reconstructPath();
        break;
      }

      const ux = this.grid.xOf(u);
      const uy = this.grid.yOf(u);
      const dirCount = this.findPrunedDirections(u, ux, uy);
      const gu = this.g[u];

      for (let i = 0; i < dirCount; i++) {
        const dx = this.dirDx[i];
        const dy = this.dirDy[i];
        const jp = this.jump(ux, uy, dx, dy);
        if (jp === -1 || this.closed[jp]) continue;

        const jx = this.grid.xOf(jp);
        const jy = this.grid.yOf(jp);
        const stepDist =
          dx !== 0 && dy !== 0
            ? Math.abs(jx - ux) * SQRT2
            : Math.abs(jx - ux) + Math.abs(jy - uy);
        const tentativeG = gu + stepDist;

        if (tentativeG < this.g[jp] - EPS) {
          this.g[jp] = tentativeG;
          this.f[jp] = tentativeG + this.heuristic(jp);
          this.parent[jp] = u;
          this.open.pushOrUpdate(jp);
          this.cellStates[jp] = VIS_OPEN;
        }
      }
    }

    this.roundElapsedMs += performance.now() - t0;

    if (!this.finished && this.open.size === 0) {
      this.finished = true;
      this.pathFound = false;
    }

    if (this.finished) {
      this.finalizeRound();
    }

    return this.finished;
  }

  solve(): boolean {
    if (this.finished) return this.pathFound;
    this.step(Number.MAX_SAFE_INTEGER);
    return this.pathFound;
  }

  onCellsChanged(changedCells: number[], currentStart: number): boolean {
    const startMoved = currentStart !== this.start;
    this.start = currentStart;

    // Same map, same start, already proven unreachable: searching again cannot help
    if (changedCells.length === 0 && this.finished && !this.pathFound && !startMoved) {
      return false;
    }

    if (changedCells.length === 0 && this.finished && this.pathFound) {
      const idxInPath = this.path.indexOf(currentStart);
      if (idxInPath !== -1) {
        this.path = this.path.slice(idxInPath);
        this.smoothedPath = smoothPath(this.grid, this.path);
        return true;
      }
    }

    this.prepareSearchRound(true);
    return this.solve();
  }

  /**
   * Computes pruned expansion directions from (ux, uy) under strict no-corner-cutting.
   */
  private findPrunedDirections(u: number, ux: number, uy: number): number {
    const grid = this.grid;
    const p = this.parent[u];
    let n = 0;

    const add = (dx: number, dy: number): void => {
      this.dirDx[n] = dx;
      this.dirDy[n] = dy;
      n++;
    };

    if (p === -1) {
      // Start node: test all 8 valid neighbors
      const nOk = grid.isWalkableXY(ux, uy - 1);
      const eOk = grid.isWalkableXY(ux + 1, uy);
      const sOk = grid.isWalkableXY(ux, uy + 1);
      const wOk = grid.isWalkableXY(ux - 1, uy);
      if (nOk) add(0, -1);
      if (eOk) add(1, 0);
      if (sOk) add(0, 1);
      if (wOk) add(-1, 0);
      if (nOk && eOk && grid.isWalkableXY(ux + 1, uy - 1)) add(1, -1);
      if (sOk && eOk && grid.isWalkableXY(ux + 1, uy + 1)) add(1, 1);
      if (sOk && wOk && grid.isWalkableXY(ux - 1, uy + 1)) add(-1, 1);
      if (nOk && wOk && grid.isWalkableXY(ux - 1, uy - 1)) add(-1, -1);
      return n;
    }

    const px = grid.xOf(p);
    const py = grid.yOf(p);
    const dx = ux === px ? 0 : ux > px ? 1 : -1;
    const dy = uy === py ? 0 : uy > py ? 1 : -1;

    if (dx !== 0 && dy !== 0) {
      // Arrived diagonally: only natural directions exist under no-corner-cutting
      const hOk = grid.isWalkableXY(ux + dx, uy);
      const vOk = grid.isWalkableXY(ux, uy + dy);
      if (hOk) add(dx, 0);
      if (vOk) add(0, dy);
      if (hOk && vOk && grid.isWalkableXY(ux + dx, uy + dy)) {
        add(dx, dy);
      }
    } else if (dx !== 0) {
      // Arrived horizontally from (ux - dx, uy)
      const fwdOk = grid.isWalkableXY(ux + dx, uy);
      if (fwdOk) add(dx, 0);

      // Forced neighbors under strict no-corner-cutting:
      // If (ux - dx, uy - 1) is blocked and (ux, uy - 1) is free, must enter (ux, uy) to turn up
      if (!grid.isWalkableXY(ux - dx, uy - 1) && grid.isWalkableXY(ux, uy - 1)) {
        add(0, -1);
        if (fwdOk && grid.isWalkableXY(ux + dx, uy - 1)) {
          add(dx, -1);
        }
      }
      if (!grid.isWalkableXY(ux - dx, uy + 1) && grid.isWalkableXY(ux, uy + 1)) {
        add(0, 1);
        if (fwdOk && grid.isWalkableXY(ux + dx, uy + 1)) {
          add(dx, 1);
        }
      }
    } else {
      // Arrived vertically from (ux, uy - dy)
      const fwdOk = grid.isWalkableXY(ux, uy + dy);
      if (fwdOk) add(0, dy);

      if (!grid.isWalkableXY(ux - 1, uy - dy) && grid.isWalkableXY(ux - 1, uy)) {
        add(-1, 0);
        if (fwdOk && grid.isWalkableXY(ux - 1, uy + dy)) {
          add(-1, dy);
        }
      }
      if (!grid.isWalkableXY(ux + 1, uy - dy) && grid.isWalkableXY(ux + 1, uy)) {
        add(1, 0);
        if (fwdOk && grid.isWalkableXY(ux + 1, uy + dy)) {
          add(1, dy);
        }
      }
    }

    return n;
  }

  /**
   * Iterative jump along direction (dx, dy) from (startX, startY).
   * Returns jump point cell index, or -1 if hitting a dead end.
   */
  private jump(startX: number, startY: number, dx: number, dy: number): number {
    const grid = this.grid;
    const w = grid.width;
    const gx = this.goalX;
    const gy = this.goalY;

    let x = startX;
    let y = startY;

    while (true) {
      const nx = x + dx;
      const ny = y + dy;

      if (!grid.isWalkableXY(nx, ny)) return -1;
      if (dx !== 0 && dy !== 0) {
        // Strict no-corner-cutting check for diagonal move
        if (!grid.isWalkableXY(x + dx, y) || !grid.isWalkableXY(x, y + dy)) {
          return -1;
        }
      }

      if (nx === gx && ny === gy) {
        return ny * w + nx;
      }

      if (dx !== 0 && dy !== 0) {
        // Diagonal ray stops if either orthogonal sub-ray hits a jump point
        if (this.jumpStraight(nx, ny, dx, 0) !== -1 || this.jumpStraight(nx, ny, 0, dy) !== -1) {
          return ny * w + nx;
        }
      } else if (dx !== 0) {
        // Horizontal forced neighbor check (strict no-corner-cutting)
        if (
          (!grid.isWalkableXY(nx - dx, ny - 1) && grid.isWalkableXY(nx, ny - 1)) ||
          (!grid.isWalkableXY(nx - dx, ny + 1) && grid.isWalkableXY(nx, ny + 1))
        ) {
          return ny * w + nx;
        }
      } else {
        // Vertical forced neighbor check (strict no-corner-cutting)
        if (
          (!grid.isWalkableXY(nx - 1, ny - dy) && grid.isWalkableXY(nx - 1, ny)) ||
          (!grid.isWalkableXY(nx + 1, ny - dy) && grid.isWalkableXY(nx + 1, ny))
        ) {
          return ny * w + nx;
        }
      }

      x = nx;
      y = ny;
    }
  }

  /**
   * Fast iterative orthogonal jump helper (avoids recursion stack overhead).
   */
  private jumpStraight(startX: number, startY: number, dx: number, dy: number): number {
    const grid = this.grid;
    const w = grid.width;
    const gx = this.goalX;
    const gy = this.goalY;

    let x = startX;
    let y = startY;

    if (dx !== 0) {
      while (true) {
        const nx = x + dx;
        if (!grid.isWalkableXY(nx, y)) return -1;
        if (nx === gx && y === gy) return y * w + nx;
        if (
          (!grid.isWalkableXY(nx - dx, y - 1) && grid.isWalkableXY(nx, y - 1)) ||
          (!grid.isWalkableXY(nx - dx, y + 1) && grid.isWalkableXY(nx, y + 1))
        ) {
          return y * w + nx;
        }
        x = nx;
      }
    } else {
      while (true) {
        const ny = y + dy;
        if (!grid.isWalkableXY(x, ny)) return -1;
        if (x === gx && ny === gy) return ny * w + x;
        if (
          (!grid.isWalkableXY(x - 1, ny - dy) && grid.isWalkableXY(x - 1, ny)) ||
          (!grid.isWalkableXY(x + 1, ny - dy) && grid.isWalkableXY(x + 1, ny))
        ) {
          return ny * w + x;
        }
        y = ny;
      }
    }
  }

  /**
   * Reconstructs the cell-by-cell path by interpolating between consecutive jump points.
   */
  private reconstructPath(): void {
    const jumpPoints: number[] = [];
    let cur = this.goal;
    let guard = 0;
    while (cur !== -1 && guard <= this.grid.size) {
      jumpPoints.push(cur);
      if (cur === this.start) break;
      cur = this.parent[cur];
      guard++;
    }

    if (jumpPoints.length === 0 || jumpPoints[jumpPoints.length - 1] !== this.start) {
      this.path = [];
      this.smoothedPath = [];
      this.pathFound = false;
      return;
    }

    jumpPoints.reverse();
    const expanded: number[] = [jumpPoints[0]];

    for (let i = 1; i < jumpPoints.length; i++) {
      let cx = this.grid.xOf(jumpPoints[i - 1]);
      let cy = this.grid.yOf(jumpPoints[i - 1]);
      const tx = this.grid.xOf(jumpPoints[i]);
      const ty = this.grid.yOf(jumpPoints[i]);
      const dx = tx === cx ? 0 : tx > cx ? 1 : -1;
      const dy = ty === cy ? 0 : ty > cy ? 1 : -1;

      while (cx !== tx || cy !== ty) {
        cx += dx;
        cy += dy;
        expanded.push(this.grid.index(cx, cy));
      }
    }

    this.path = expanded;
    this.smoothedPath = smoothPath(this.grid, this.path);
  }

  private finalizeRound(): void {
    const opsUsed = this.open.ops - this.roundStartOps;
    this.lastReplanMs = this.roundElapsedMs;
    this.totalPlanMs += this.roundElapsedMs;
    this.lastExpandedNodes = this.roundExpanded;
    this.totalExpandedNodes += this.roundExpanded;
    this.lastHeapOps = opsUsed;
    this.totalHeapOps += opsUsed;
    this.replanCount++;
  }

  getPath(): number[] {
    return this.path;
  }

  getMetrics(): PlannerMetrics {
    const pathLength = this.pathFound ? this.grid.computePathCost(this.path) : Infinity;
    const smoothedPathLength = this.pathFound
      ? computeEuclideanPathLength(this.grid, this.smoothedPath)
      : Infinity;
    const memoryBytesEstimate =
      this.g.byteLength +
      this.f.byteLength +
      this.parent.byteLength +
      this.closed.byteLength +
      this.cellStates.byteLength +
      this.open.memoryBytesEstimate;

    return {
      algorithm: this.id,
      lastReplanMs: this.lastReplanMs,
      totalPlanMs: this.totalPlanMs,
      lastExpandedNodes: this.lastExpandedNodes,
      totalExpandedNodes: this.totalExpandedNodes,
      lastHeapOps: this.lastHeapOps,
      totalHeapOps: this.totalHeapOps,
      replanCount: this.replanCount,
      pathLength,
      smoothedPathLength,
      pathFound: this.pathFound,
      openSetSize: this.open.size,
      memoryBytesEstimate,
    };
  }

  getVisualState(): PlannerVisualState {
    return {
      cellStates: this.cellStates,
      path: this.path,
      smoothedPath: this.smoothedPath,
    };
  }
}
