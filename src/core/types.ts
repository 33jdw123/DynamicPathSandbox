import type { GridMap } from './grid';

export type HeuristicType = 'octile' | 'euclidean' | 'manhattan';

export type AlgorithmId = 'dijkstra' | 'astar' | 'jps' | 'dstar_lite' | 'rrt_star';

export interface PlannerOptions {
  heuristic?: HeuristicType;
  tieBreaking?: boolean;
}

export interface PlannerMetrics {
  algorithm: AlgorithmId;
  lastReplanMs: number;
  totalPlanMs: number;
  lastExpandedNodes: number;
  totalExpandedNodes: number;
  lastHeapOps: number;
  totalHeapOps: number;
  replanCount: number;
  pathLength: number;
  smoothedPathLength: number;
  pathFound: boolean;
  openSetSize: number;
  memoryBytesEstimate: number;
}

/**
 * Cell visualization states stored in a flat Uint8Array for fast Canvas rendering:
 * 0 = unvisited
 * 1 = visited / closed in an earlier round
 * 2 = expanded in the most recent plan / replan round
 * 3 = currently in open set
 */
export const VIS_UNVISITED = 0;
export const VIS_HISTORY = 1;
export const VIS_RECENT = 2;
export const VIS_OPEN = 3;

export interface PlannerVisualState {
  cellStates: Uint8Array;
  path: number[];
  smoothedPath: number[];
  /** Optional continuous-space RRT* search tree edges: flat [x1, y1, x2, y2, ...] in grid coords */
  treeEdges?: Float32Array;
  /** Optional continuous-space trajectory: flat [x0, y0, x1, y1, ...] in grid coords */
  continuousPath?: Float32Array;
}

export interface IPathPlanner {
  readonly id: AlgorithmId;
  readonly name: string;

  init(grid: GridMap, start: number, goal: number, options?: PlannerOptions): void;

  /**
   * Perform up to `maxExpansions` search steps.
   * Returns `true` when planning has finished (either path found or exhausted).
   */
  step(maxExpansions?: number): boolean;

  /**
   * Run search to completion. Returns `true` if a valid path exists.
   */
  solve(): boolean;

  /**
   * Notify planner that effective walkable states of `changedCells` have flipped
   * and/or the agent has moved to `currentStart`. Performs replanning and returns
   * whether a valid path exists.
   */
  onCellsChanged(changedCells: number[], currentStart: number): boolean;

  getPath(): number[];
  getMetrics(): PlannerMetrics;
  getVisualState(): PlannerVisualState;
}
