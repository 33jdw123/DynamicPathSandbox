import { DIR_DX, DIR_DY, type GridMap } from '../core/grid';
import { IndexedMinHeap } from '../core/heap';
import { getHeuristicFn, type HeuristicFn } from '../core/heuristics';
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

const EPS = 1e-9;

function approxEq(a: number, b: number): boolean {
  if (a === b) return true; // Handles Infinity === Infinity
  if (!Number.isFinite(a) || !Number.isFinite(b)) return false;
  return Math.abs(a - b) < EPS;
}

function keyLessThan(a1: number, a2: number, b1: number, b2: number): boolean {
  if (a1 < b1 - EPS) return true;
  if (a1 > b1 + EPS) return false;
  return a2 < b2 - EPS;
}

/**
 * Optimized D* Lite (Koenig & Likhachev, AAAI 2002) incremental heuristic search.
 * Searches backwards from `goal` to `start` and repairs only locally inconsistent
 * vertices when dynamic obstacles appear or disappear, avoiding full re-computation.
 */
export class DStarLitePlanner implements IPathPlanner {
  readonly id: AlgorithmId = 'dstar_lite';
  readonly name = 'D* Lite (Incremental)';

  private grid!: GridMap;
  private start = -1;
  private sLast = -1;
  private goal = -1;
  private km = 0;

  private options: PlannerOptions = { heuristic: 'octile', tieBreaking: false };
  private hFn: HeuristicFn = getHeuristicFn('octile', false);

  private g!: Float64Array;
  private rhs!: Float64Array;
  private k1!: Float64Array;
  private k2!: Float64Array;
  private cellStates!: Uint8Array;
  private open!: IndexedMinHeap;

  // Scratchpad buffers (zero inner-loop allocations)
  private readonly nbrIdx = new Int32Array(8);
  private readonly nbrCost = new Float64Array(8);
  private affectedStamp!: Int32Array;
  private stampCounter = 0;
  private affectedList: number[] = [];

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
    this.sLast = start;
    this.goal = goal;
    this.km = 0;
    this.options = {
      heuristic: options?.heuristic ?? 'octile',
      tieBreaking: options?.tieBreaking ?? false,
    };
    // D* Lite is only correct with a consistent heuristic. Manhattan and the (1 + 1e-4)
    // tie-breaking scale both overestimate 8-connected distances, which leaves stale
    // g-values on the path and makes solvable maps look like NO_PATH, so neither is used.
    this.hFn = getHeuristicFn(
      this.options.heuristic === 'manhattan' ? 'octile' : this.options.heuristic
    );

    const n = grid.size;
    this.g = new Float64Array(n).fill(Infinity);
    this.rhs = new Float64Array(n).fill(Infinity);
    this.k1 = new Float64Array(n).fill(Infinity);
    this.k2 = new Float64Array(n).fill(Infinity);
    this.cellStates = new Uint8Array(n);
    this.affectedStamp = new Int32Array(n);
    this.stampCounter = 0;

    this.open = new IndexedMinHeap(n, (a, b) => {
      const d1 = this.k1[a] - this.k1[b];
      if (Math.abs(d1) > EPS) return d1;
      const d2 = this.k2[a] - this.k2[b];
      if (Math.abs(d2) > EPS) return d2;
      return a - b;
    });

    this.path = [];
    this.smoothedPath = [];
    this.pathFound = false;

    this.lastReplanMs = 0;
    this.totalPlanMs = 0;
    this.lastExpandedNodes = 0;
    this.totalExpandedNodes = 0;
    this.lastHeapOps = 0;
    this.totalHeapOps = 0;
    this.replanCount = 0;

    this.cellStates.fill(VIS_UNVISITED);
    this.roundStartOps = this.open.ops;
    this.roundExpanded = 0;
    this.roundElapsedMs = 0;

    if (this.grid.isWalkable(this.goal)) {
      this.rhs[this.goal] = 0;
      this.setVertexKey(this.goal);
      this.open.pushOrUpdate(this.goal);
      this.cellStates[this.goal] = VIS_OPEN;
    }

    this.finished = false;
  }

  private heuristic(a: number, b: number): number {
    return this.hFn(
      this.grid.xOf(a),
      this.grid.yOf(a),
      this.grid.xOf(b),
      this.grid.yOf(b)
    );
  }

  private setVertexKey(s: number): void {
    const minVal = this.g[s] < this.rhs[s] ? this.g[s] : this.rhs[s];
    if (!Number.isFinite(minVal)) {
      this.k1[s] = Infinity;
      this.k2[s] = Infinity;
    } else {
      this.k1[s] = minVal + this.heuristic(this.start, s) + this.km;
      this.k2[s] = minVal;
    }
  }

  private computeStartKey(): [number, number] {
    const minVal =
      this.g[this.start] < this.rhs[this.start]
        ? this.g[this.start]
        : this.rhs[this.start];
    if (!Number.isFinite(minVal)) {
      return [Infinity, Infinity];
    }
    return [minVal + this.km, minVal];
  }

  private syncVertexInHeap(u: number): void {
    if (!approxEq(this.g[u], this.rhs[u])) {
      this.setVertexKey(u);
      this.open.pushOrUpdate(u);
      this.cellStates[u] = VIS_OPEN;
    } else {
      this.open.remove(u);
      if (this.cellStates[u] === VIS_OPEN) {
        this.cellStates[u] = VIS_HISTORY;
      }
    }
  }

  private updateVertex(u: number): void {
    if (u === this.goal) {
      this.rhs[u] = this.grid.isWalkable(u) ? 0 : Infinity;
    } else if (!this.grid.isWalkable(u)) {
      this.rhs[u] = Infinity;
    } else {
      const count = this.grid.getNeighbors(u, this.nbrIdx, this.nbrCost);
      let best = Infinity;
      for (let i = 0; i < count; i++) {
        const s = this.nbrIdx[i];
        const cand = this.nbrCost[i] + this.g[s];
        if (cand < best) {
          best = cand;
        }
      }
      this.rhs[u] = best;
    }

    this.syncVertexInHeap(u);
  }

  private needsMoreWork(): boolean {
    if (!this.grid.isWalkable(this.start) || !this.grid.isWalkable(this.goal)) {
      return false;
    }
    const top = this.open.peek();
    if (top === -1) return false;
    const [sk1, sk2] = this.computeStartKey();
    return (
      keyLessThan(this.k1[top], this.k2[top], sk1, sk2) ||
      !approxEq(this.rhs[this.start], this.g[this.start])
    );
  }

  step(maxExpansions = 1): boolean {
    if (this.finished) return true;

    const t0 = performance.now();
    let count = 0;

    while (count < maxExpansions && this.needsMoreWork()) {
      const u = this.open.peek();
      const kOld1 = this.k1[u];
      const kOld2 = this.k2[u];

      const minVal = this.g[u] < this.rhs[u] ? this.g[u] : this.rhs[u];
      const kNew1 = Number.isFinite(minVal)
        ? minVal + this.heuristic(this.start, u) + this.km
        : Infinity;
      const kNew2 = minVal;

      this.open.pop();

      if (keyLessThan(kOld1, kOld2, kNew1, kNew2)) {
        // Lazy key update due to km shift: reinsert with fresh key (counted in heapOps, not a neighbor expansion)
        this.k1[u] = kNew1;
        this.k2[u] = kNew2;
        this.open.pushOrUpdate(u);
        this.cellStates[u] = VIS_OPEN;
      } else if (this.g[u] > this.rhs[u] + EPS) {
        // Locally overconsistent: lower g[u] and propagate improvement to predecessors
        this.roundExpanded++;
        count++;
        this.g[u] = this.rhs[u];
        this.cellStates[u] = VIS_RECENT;

        const nCount = this.grid.getNeighbors(u, this.nbrIdx, this.nbrCost);
        for (let i = 0; i < nCount; i++) {
          const s = this.nbrIdx[i];
          if (s !== this.goal) {
            const cand = this.nbrCost[i] + this.g[u];
            if (cand < this.rhs[s] - EPS) {
              this.rhs[s] = cand;
              this.syncVertexInHeap(s);
            }
          }
        }
      } else {
        // Locally underconsistent: raise g[u] to Infinity and repair u + all geometric neighbors
        this.roundExpanded++;
        count++;
        this.g[u] = Infinity;
        this.cellStates[u] = VIS_RECENT;

        this.updateVertex(u);

        const ux = this.grid.xOf(u);
        const uy = this.grid.yOf(u);
        const w = this.grid.width;
        const h = this.grid.height;

        for (let d = 0; d < 8; d++) {
          const nx = ux + DIR_DX[d];
          const ny = uy + DIR_DY[d];
          if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
          const s = ny * w + nx;
          this.updateVertex(s);
        }
      }
    }

    if (!this.needsMoreWork()) {
      this.finished = true;
      this.extractPath();
    }

    // Path extraction is part of the replan cost, as it is for A* and JPS
    this.roundElapsedMs += performance.now() - t0;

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
    const t0 = performance.now();

    const startMoved = currentStart !== this.start;
    if (startMoved) {
      this.start = currentStart;
    }

    if (changedCells.length === 0) {
      // No obstacles changed: simply re-extract path from updated start using existing g-table!
      if (this.needsMoreWork()) {
        this.demoteRecentCells();
        this.roundStartOps = this.open.ops;
        this.roundExpanded = 0;
        this.roundElapsedMs = 0;
        this.km += this.heuristic(this.sLast, this.start);
        this.sLast = this.start;
        this.finished = false;
        return this.solve();
      }

      // Not a replan: keep the metrics of the last real one, like the other planners do
      this.extractPath();
      return this.pathFound;
    }

    this.demoteRecentCells();

    // Update km only when map changes occur after agent movement (Koenig & Likhachev Fig. 4)
    if (this.sLast !== this.start) {
      this.km += this.heuristic(this.sLast, this.start);
      this.sLast = this.start;
    }

    this.roundStartOps = this.open.ops;
    this.roundExpanded = 0;
    this.roundElapsedMs = 0;

    // Collect every changed cell and its 8 geometric neighbors.
    // Under strict no-corner-cutting, all endpoints of direct and flanked diagonal edges
    // incident to `c` are guaranteed to lie inside {c} U 8-neighbors(c).
    this.stampCounter++;
    const stamp = this.stampCounter;
    this.affectedList.length = 0;

    const w = this.grid.width;
    const h = this.grid.height;

    for (let i = 0; i < changedCells.length; i++) {
      const c = changedCells[i];
      if (this.affectedStamp[c] !== stamp) {
        this.affectedStamp[c] = stamp;
        this.affectedList.push(c);
      }
      const cx = c % w;
      const cy = (c / w) | 0;
      for (let d = 0; d < 8; d++) {
        const nx = cx + DIR_DX[d];
        const ny = cy + DIR_DY[d];
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
        const nIdx = ny * w + nx;
        if (this.affectedStamp[nIdx] !== stamp) {
          this.affectedStamp[nIdx] = stamp;
          this.affectedList.push(nIdx);
        }
      }
    }

    for (let i = 0; i < this.affectedList.length; i++) {
      this.updateVertex(this.affectedList[i]);
    }

    this.roundElapsedMs += performance.now() - t0;
    this.finished = false;
    return this.solve();
  }

  /** Demotes the previous round's recent expansions to historical shading. */
  private demoteRecentCells(): void {
    const states = this.cellStates;
    for (let i = 0; i < states.length; i++) {
      if (states[i] === VIS_RECENT) {
        states[i] = VIS_HISTORY;
      }
    }
  }

  private extractPath(): void {
    if (
      !this.grid.isWalkable(this.start) ||
      !this.grid.isWalkable(this.goal) ||
      !Number.isFinite(this.g[this.start])
    ) {
      this.path = [];
      this.smoothedPath = [];
      this.pathFound = false;
      return;
    }

    const result: number[] = [this.start];
    let cur = this.start;
    const maxSteps = this.grid.size;

    while (cur !== this.goal && result.length <= maxSteps) {
      const nCount = this.grid.getNeighbors(cur, this.nbrIdx, this.nbrCost);
      let bestNext = -1;
      let bestTotal = Infinity;
      let bestG = Infinity;

      for (let i = 0; i < nCount; i++) {
        const v = this.nbrIdx[i];
        const gv = this.g[v];
        if (!Number.isFinite(gv)) continue;
        const total = this.nbrCost[i] + gv;
        if (
          total < bestTotal - EPS ||
          (Math.abs(total - bestTotal) <= EPS && gv < bestG - EPS)
        ) {
          bestTotal = total;
          bestG = gv;
          bestNext = v;
        }
      }

      if (bestNext === -1 || !Number.isFinite(bestTotal)) {
        this.path = [];
        this.smoothedPath = [];
        this.pathFound = false;
        return;
      }

      result.push(bestNext);
      cur = bestNext;
    }

    if (cur !== this.goal) {
      this.path = [];
      this.smoothedPath = [];
      this.pathFound = false;
      return;
    }

    this.path = result;
    this.smoothedPath = smoothPath(this.grid, this.path);
    this.pathFound = true;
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
      this.rhs.byteLength +
      this.k1.byteLength +
      this.k2.byteLength +
      this.cellStates.byteLength +
      this.affectedStamp.byteLength +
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
