import type { GridMap } from '../core/grid';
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

const EPS = 1e-12;

/**
 * Shared Best-First / A* / Dijkstra search engine backed by IndexedMinHeap.
 * On dynamic map edits (`onCellsChanged`), performs a full replan from `currentStart`,
 * serving as the exact optimality oracle (Dijkstra) and full-replan baseline (A*).
 */
export class AStarPlanner implements IPathPlanner {
  readonly id: AlgorithmId;
  readonly name: string;
  private readonly useHeuristic: boolean;

  private grid!: GridMap;
  private start = -1;
  private goal = -1;
  private options: PlannerOptions = { heuristic: 'octile', tieBreaking: false };
  private hFn: HeuristicFn = getHeuristicFn('octile', false);

  private g!: Float64Array;
  private f!: Float64Array;
  private parent!: Int32Array;
  private closed!: Uint8Array;
  private cellStates!: Uint8Array;
  private open!: IndexedMinHeap;

  private readonly nbrIdx = new Int32Array(8);
  private readonly nbrCost = new Float64Array(8);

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

  constructor(id: 'dijkstra' | 'astar' = 'astar') {
    this.id = id;
    this.useHeuristic = id === 'astar';
    this.name = id === 'dijkstra' ? 'Dijkstra' : 'A* (Full Replan)';
  }

  init(grid: GridMap, start: number, goal: number, options?: PlannerOptions): void {
    this.grid = grid;
    this.start = start;
    this.goal = goal;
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
      // Tie-break toward higher g-score (closer to goal)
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
    this.f[this.start] = this.heuristic(this.start, this.goal);
    this.open.pushOrUpdate(this.start);
    this.cellStates[this.start] = VIS_OPEN;
    this.finished = false;
  }

  private heuristic(fromIdx: number, toIdx: number): number {
    if (!this.useHeuristic) return 0;
    return this.hFn(
      this.grid.xOf(fromIdx),
      this.grid.yOf(fromIdx),
      this.grid.xOf(toIdx),
      this.grid.yOf(toIdx)
    );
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

      const nbrCount = this.grid.getNeighbors(u, this.nbrIdx, this.nbrCost);
      const gu = this.g[u];

      for (let i = 0; i < nbrCount; i++) {
        const v = this.nbrIdx[i];
        if (this.closed[v]) continue;

        const tentativeG = gu + this.nbrCost[i];
        if (tentativeG < this.g[v] - EPS) {
          this.g[v] = tentativeG;
          this.f[v] = tentativeG + this.heuristic(v, this.goal);
          this.parent[v] = u;
          this.open.pushOrUpdate(v);
          this.cellStates[v] = VIS_OPEN;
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
      // Agent simply advanced along an unchanged map: slice existing path if valid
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

  private reconstructPath(): void {
    const rev: number[] = [];
    let cur = this.goal;
    let guard = 0;
    while (cur !== -1 && guard <= this.grid.size) {
      rev.push(cur);
      if (cur === this.start) break;
      cur = this.parent[cur];
      guard++;
    }
    if (rev.length === 0 || rev[rev.length - 1] !== this.start) {
      this.path = [];
      this.smoothedPath = [];
      this.pathFound = false;
      return;
    }
    rev.reverse();
    this.path = rev;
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
