import type { GridMap } from '../core/grid';
import { KDTree2D } from '../core/kdtree';
import {
  VIS_HISTORY,
  VIS_RECENT,
  VIS_UNVISITED,
  type AlgorithmId,
  type IPathPlanner,
  type PlannerMetrics,
  type PlannerOptions,
  type PlannerVisualState,
} from '../core/types';
import { hasLineOfSight } from './smoothing';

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

/**
 * Informed RRT* (Karaman & Frazzoli 2011 + Gammell et al. 2014) continuous-space
 * anytime sampling planner backed by a 2D KD-Tree for O(log N) nearest-neighbor
 * and rewiring-radius queries.
 *
 * Demonstrates the trade-offs between discrete grid search (A* / JPS / D* Lite)
 * and continuous any-angle sampling with asymptotic optimality.
 */
export class RRTStarPlanner implements IPathPlanner {
  readonly id: AlgorithmId = 'rrt_star';
  readonly name = 'RRT* + KD-Tree (连续采样)';

  private grid!: GridMap;
  private start = -1;
  private goal = -1;
  private startX = 0;
  private startY = 0;
  private goalX = 0;
  private goalY = 0;

  private readonly kdTree = new KDTree2D();
  private nodeX: number[] = [];
  private nodeY: number[] = [];
  private parent: number[] = [];
  private cost: number[] = [];
  private children: number[][] = [];

  private cellStates!: Uint8Array;
  private path: number[] = [];
  /** For each cell of `path`, the index of the continuousPath segment it came from */
  private pathSegment: number[] = [];
  private continuousPath = new Float32Array(0);
  private treeEdges = new Float32Array(0);

  private finished = true;
  private pathFound = false;
  private bestGoalNode = -1;
  private bestGoalCost = Infinity;

  private maxSamples = 1400;
  private samplesDrawn = 0;
  private postGoalRefineBudget = 0;
  private rng: () => number = mulberry32(20261218);
  private seedCounter = 20261218;
  private readonly rewireBuf: number[] = [];

  // Metrics
  private lastReplanMs = 0;
  private totalPlanMs = 0;
  private lastExpandedNodes = 0;
  private totalExpandedNodes = 0;
  private lastHeapOps = 0; // tracks KD-Tree node visits for apples-to-apples query effort
  private totalHeapOps = 0;
  private replanCount = 0;
  private roundStartVisits = 0;
  private roundExpanded = 0;
  private roundElapsedMs = 0;

  init(grid: GridMap, start: number, goal: number, _options?: PlannerOptions): void {
    this.grid = grid;
    this.start = start;
    this.goal = goal;
    this.cellStates = new Uint8Array(grid.size);
    this.maxSamples = Math.max(600, Math.min(1200, Math.round(grid.size * 0.55)));

    this.lastReplanMs = 0;
    this.totalPlanMs = 0;
    this.lastExpandedNodes = 0;
    this.totalExpandedNodes = 0;
    this.lastHeapOps = 0;
    this.totalHeapOps = 0;
    this.replanCount = 0;
    this.seedCounter = 20261218;

    this.prepareSearchRound(false);
  }

  private prepareSearchRound(preserveHistory: boolean): void {
    this.startX = this.grid.xOf(this.start) + 0.5;
    this.startY = this.grid.yOf(this.start) + 0.5;
    this.goalX = this.grid.xOf(this.goal) + 0.5;
    this.goalY = this.grid.yOf(this.goal) + 0.5;

    this.kdTree.clear();
    this.nodeX = [];
    this.nodeY = [];
    this.parent = [];
    this.cost = [];
    this.children = [];
    this.path = [];
    this.continuousPath = new Float32Array(0);
    this.treeEdges = new Float32Array(0);
    this.pathFound = false;
    this.bestGoalNode = -1;
    this.bestGoalCost = Infinity;
    this.samplesDrawn = 0;
    this.postGoalRefineBudget = 0;
    this.rng = mulberry32(this.seedCounter++);

    if (preserveHistory) {
      for (let i = 0; i < this.cellStates.length; i++) {
        if (this.cellStates[i] === VIS_RECENT) {
          this.cellStates[i] = VIS_HISTORY;
        }
      }
    } else {
      this.cellStates.fill(VIS_UNVISITED);
    }

    this.roundStartVisits = this.kdTree.nodeVisits;
    this.roundExpanded = 0;
    this.roundElapsedMs = 0;

    if (!this.grid.isWalkable(this.start) || !this.grid.isWalkable(this.goal)) {
      this.finished = true;
      this.finalizeRound();
      return;
    }

    // Add root node at start
    this.addTreeNode(this.startX, this.startY, -1, 0);

    if (this.start === this.goal) {
      this.bestGoalNode = 0;
      this.bestGoalCost = 0;
      this.pathFound = true;
      this.finished = true;
      this.extractPath();
      this.packTreeEdges();
      this.finalizeRound();
      return;
    }

    // Fast path: if direct collision-free line of sight exists, still seed tree cleanly
    if (this.isSegmentFree(this.startX, this.startY, this.goalX, this.goalY)) {
      const dist = Math.hypot(this.goalX - this.startX, this.goalY - this.startY);
      const gid = this.addTreeNode(this.goalX, this.goalY, 0, dist);
      this.bestGoalNode = gid;
      this.bestGoalCost = dist;
      this.pathFound = true;
      this.postGoalRefineBudget = 60; // show a few samples then finish crisply
    }

    this.finished = false;
  }

  private addTreeNode(x: number, y: number, parentId: number, nodeCost: number): number {
    const id = this.nodeX.length;
    this.nodeX.push(x);
    this.nodeY.push(y);
    this.parent.push(parentId);
    this.cost.push(nodeCost);
    this.children.push([]);
    if (parentId !== -1) {
      this.children[parentId].push(id);
    }
    this.kdTree.insert(id, x, y);

    const cx = Math.max(0, Math.min(this.grid.width - 1, Math.floor(x)));
    const cy = Math.max(0, Math.min(this.grid.height - 1, Math.floor(y)));
    this.cellStates[this.grid.index(cx, cy)] = VIS_RECENT;
    return id;
  }

  /**
   * Fine-grained continuous collision check along segment (x1, y1) -> (x2, y2).
   * Enforces walkability and prevents corner pinching on grid corners.
   */
  private isSegmentFree(x1: number, y1: number, x2: number, y2: number): boolean {
    const dx = x2 - x1;
    const dy = y2 - y1;
    const len = Math.hypot(dx, dy);
    if (len < 1e-6) {
      return this.grid.isWalkableXY(Math.floor(x1), Math.floor(y1));
    }

    const steps = Math.max(2, Math.ceil(len / 0.22));
    let prevCx = Math.floor(x1);
    let prevCy = Math.floor(y1);
    if (!this.grid.isWalkableXY(prevCx, prevCy)) return false;

    for (let i = 1; i <= steps; i++) {
      const t = i / steps;
      const px = x1 + dx * t;
      const py = y1 + dy * t;
      const cx = Math.floor(px);
      const cy = Math.floor(py);

      if (!this.grid.isWalkableXY(cx, cy)) return false;

      // Prevent diagonal corner clipping when stepping diagonally across a grid vertex
      if (cx !== prevCx && cy !== prevCy) {
        if (!this.grid.isWalkableXY(cx, prevCy) || !this.grid.isWalkableXY(prevCx, cy)) {
          return false;
        }
      }
      prevCx = cx;
      prevCy = cy;
    }

    return true;
  }

  /**
   * Samples a point using Goal Bias (10%) or Informed Elliptical Sampling
   * once a valid path has been discovered (Informed RRT*).
   */
  private samplePoint(): [number, number] {
    const r = this.rng();
    if (r < 0.1) {
      return [this.goalX, this.goalY];
    }

    // Informed RRT* elliptical sampling once a solution exists
    if (this.pathFound && Number.isFinite(this.bestGoalCost)) {
      const cMin = Math.hypot(this.goalX - this.startX, this.goalY - this.startY);
      const cBest = this.bestGoalCost;
      if (cBest > cMin + 0.05) {
        const a = cBest * 0.5;
        const b = Math.sqrt(Math.max(0.01, cBest * cBest - cMin * cMin)) * 0.5;
        const theta = Math.atan2(this.goalY - this.startY, this.goalX - this.startX);
        const cosT = Math.cos(theta);
        const sinT = Math.sin(theta);

        // Uniform point in unit disk
        const rad = Math.sqrt(this.rng());
        const ang = this.rng() * Math.PI * 2;
        const lx = rad * Math.cos(ang) * a;
        const ly = rad * Math.sin(ang) * b;

        const mx = (this.startX + this.goalX) * 0.5;
        const my = (this.startY + this.goalY) * 0.5;
        const sx = mx + cosT * lx - sinT * ly;
        const sy = my + sinT * lx + cosT * ly;

        if (sx >= 0.05 && sx < this.grid.width - 0.05 && sy >= 0.05 && sy < this.grid.height - 0.05) {
          return [sx, sy];
        }
      }
    }

    return [
      0.05 + this.rng() * (this.grid.width - 0.1),
      0.05 + this.rng() * (this.grid.height - 0.1),
    ];
  }

  private propagateCostDelta(nodeId: number, delta: number): void {
    const stack: number[] = [nodeId];
    let guard = 0;
    const limit = this.nodeX.length + 2;
    while (stack.length > 0 && guard < limit) {
      guard++;
      const cur = stack.pop()!;
      const kids = this.children[cur];
      for (let i = 0; i < kids.length; i++) {
        const kid = kids[i];
        this.cost[kid] += delta;
        if (kid === this.bestGoalNode) {
          this.bestGoalCost = this.cost[kid];
        }
        stack.push(kid);
      }
    }
  }

  step(maxExpansions = 1): boolean {
    if (this.finished) return true;

    const t0 = performance.now();
    const stepSize = Math.max(2.2, Math.min(3.8, Math.min(this.grid.width, this.grid.height) * 0.075));
    const goalSnapRadius = stepSize * 1.15;

    let count = 0;
    while (count < maxExpansions && this.samplesDrawn < this.maxSamples) {
      this.samplesDrawn++;
      count++;

      if (this.pathFound) {
        this.postGoalRefineBudget--;
        if (this.postGoalRefineBudget <= 0) {
          this.finished = true;
          break;
        }
      }

      const [rx, ry] = this.samplePoint();
      if (!this.grid.isWalkableXY(Math.floor(rx), Math.floor(ry))) continue;

      const nearest = this.kdTree.nearest(rx, ry);
      if (!nearest || nearest.id === this.bestGoalNode) continue;

      const nx = this.nodeX[nearest.id];
      const ny = this.nodeY[nearest.id];
      const d = Math.sqrt(nearest.distSq);

      let newX = rx;
      let newY = ry;
      if (d > stepSize) {
        const inv = stepSize / d;
        newX = nx + (rx - nx) * inv;
        newY = ny + (ry - ny) * inv;
      }

      if (!this.isSegmentFree(nx, ny, newX, newY)) continue;

      // RRT* optimal parent selection via KD-Tree radius search
      const n = Math.max(2, this.nodeX.length);
      const rewireRadius = Math.min(stepSize * 2.2, 16 * Math.sqrt(Math.log(n) / n) + stepSize * 0.7);
      const nbrCount = this.kdTree.radiusSearch(newX, newY, rewireRadius, this.rewireBuf);

      let bestParent = nearest.id;
      let bestCost = this.cost[nearest.id] + Math.hypot(newX - nx, newY - ny);

      for (let i = 0; i < nbrCount; i++) {
        const candId = this.rewireBuf[i];
        if (candId === this.bestGoalNode) continue;
        const candDist = Math.hypot(newX - this.nodeX[candId], newY - this.nodeY[candId]);
        const candCost = this.cost[candId] + candDist;
        if (
          candCost < bestCost - 1e-6 &&
          this.isSegmentFree(this.nodeX[candId], this.nodeY[candId], newX, newY)
        ) {
          bestCost = candCost;
          bestParent = candId;
        }
      }

      const newId = this.addTreeNode(newX, newY, bestParent, bestCost);
      this.roundExpanded++;

      // RRT* rewiring pass
      for (let i = 0; i < nbrCount; i++) {
        const nbrId = this.rewireBuf[i];
        if (nbrId === bestParent || nbrId === 0 || nbrId === this.bestGoalNode) continue;
        const distToNbr = Math.hypot(this.nodeX[nbrId] - newX, this.nodeY[nbrId] - newY);
        const rewiredCost = bestCost + distToNbr;
        if (
          rewiredCost < this.cost[nbrId] - 1e-6 &&
          this.isSegmentFree(newX, newY, this.nodeX[nbrId], this.nodeY[nbrId])
        ) {
          const oldParent = this.parent[nbrId];
          if (oldParent !== -1) {
            const siblings = this.children[oldParent];
            const sIdx = siblings.indexOf(nbrId);
            if (sIdx !== -1) siblings.splice(sIdx, 1);
          }
          const delta = rewiredCost - this.cost[nbrId];
          this.parent[nbrId] = newId;
          this.cost[nbrId] = rewiredCost;
          this.children[newId].push(nbrId);
          this.propagateCostDelta(nbrId, delta);
        }
      }

      // Check direct connection to goal
      const distToGoal = Math.hypot(this.goalX - newX, this.goalY - newY);
      if (
        distToGoal <= goalSnapRadius &&
        this.isSegmentFree(newX, newY, this.goalX, this.goalY)
      ) {
        const totalCost = bestCost + distToGoal;
        if (!this.pathFound) {
          const gid = this.addTreeNode(this.goalX, this.goalY, newId, totalCost);
          this.bestGoalNode = gid;
          this.bestGoalCost = totalCost;
          this.pathFound = true;
          this.postGoalRefineBudget = 200; // refine path quality via Informed RRT*
        } else if (totalCost < this.cost[this.bestGoalNode] - 1e-5) {
          // Re-parent existing goal sink node to strictly shorter terminal branch
          const gid = this.bestGoalNode;
          const oldParent = this.parent[gid];
          if (oldParent !== -1) {
            const siblings = this.children[oldParent];
            const sIdx = siblings.indexOf(gid);
            if (sIdx !== -1) siblings.splice(sIdx, 1);
          }
          this.parent[gid] = newId;
          this.cost[gid] = totalCost;
          this.children[newId].push(gid);
          this.bestGoalCost = totalCost;
        }
      }
    }

    if (this.samplesDrawn >= this.maxSamples) {
      this.finished = true;
    }

    // Path extraction is part of the replan cost; packing tree edges is only for drawing
    this.extractPath();
    this.roundElapsedMs += performance.now() - t0;
    this.packTreeEdges();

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
    this.start = currentStart;

    const idxInPath = this.pathFound ? this.path.indexOf(currentStart) : -1;
    if (idxInPath !== -1) {
      this.trimPathTo(idxInPath);
      if (changedCells.length === 0 && this.finished) return true;
    }

    // Check if existing continuous path is still completely collision-free when obstacles changed
    if (
      changedCells.length > 0 &&
      this.finished &&
      idxInPath !== -1 &&
      this.continuousPath.length >= 4
    ) {
      // The rasterized cells may cut a corner that the continuous line itself clears
      let blocked = !Number.isFinite(this.grid.computePathCost(this.path));
      for (let i = 0; i < changedCells.length; i++) {
        // If any obstacle was REMOVED, replan to discover shorter routes;
        // if added, check whether it intersects our continuous path!
        if (this.grid.isWalkable(changedCells[i])) {
          blocked = true;
          break;
        }
      }
      if (!blocked) {
        for (let i = 0; i < this.continuousPath.length - 2; i += 2) {
          if (
            !this.isSegmentFree(
              this.continuousPath[i],
              this.continuousPath[i + 1],
              this.continuousPath[i + 2],
              this.continuousPath[i + 3]
            )
          ) {
            blocked = true;
            break;
          }
        }
      }
      if (!blocked) return true;
    }

    this.prepareSearchRound(true);
    return this.solve();
  }

  /**
   * Drops the part of the path the agent has already travelled, so that the reported
   * length and the collision check only cover what is still ahead.
   */
  private trimPathTo(idxInPath: number): void {
    if (idxInPath === 0) return;
    const seg = this.pathSegment[idxInPath];
    const c = this.continuousPath;
    const x0 = c[seg * 2];
    const y0 = c[seg * 2 + 1];
    const dx = c[seg * 2 + 2] - x0;
    const dy = c[seg * 2 + 3] - y0;
    const cell = this.path[idxInPath];

    // Restart from the point of the current segment closest to the agent's cell centre
    const lenSq = dx * dx + dy * dy;
    const along =
      (this.grid.xOf(cell) + 0.5 - x0) * dx + (this.grid.yOf(cell) + 0.5 - y0) * dy;
    const t = lenSq > 0 ? Math.max(0, Math.min(1, along / lenSq)) : 1;

    const rest = c.slice(seg * 2);
    rest[0] = x0 + dx * t;
    rest[1] = y0 + dy * t;
    this.continuousPath = rest;
    this.path = this.path.slice(idxInPath);
    this.pathSegment = this.pathSegment.slice(idxInPath).map((s) => s - seg);
  }

  /** Packs tree edges for live Canvas rendering. */
  private packTreeEdges(): void {
    const edgeCount = Math.max(0, this.nodeX.length - 1);
    const edges = new Float32Array(edgeCount * 4);
    let ePtr = 0;
    for (let i = 1; i < this.nodeX.length; i++) {
      const p = this.parent[i];
      if (p === -1) continue;
      edges[ePtr++] = this.nodeX[p];
      edges[ePtr++] = this.nodeY[p];
      edges[ePtr++] = this.nodeX[i];
      edges[ePtr++] = this.nodeY[i];
    }
    this.treeEdges = edges.subarray(0, ePtr);
  }

  /** Extracts the best continuous path and projects it onto walkable grid cells for agent movement. */
  private extractPath(): void {
    if (!this.pathFound || this.bestGoalNode === -1) {
      this.continuousPath = new Float32Array(0);
      this.path = [];
      this.pathSegment = [];
      return;
    }

    const revNodes: number[] = [];
    let cur = this.bestGoalNode;
    let guard = 0;
    while (cur !== -1 && guard <= this.nodeX.length) {
      revNodes.push(cur);
      if (cur === 0) break;
      cur = this.parent[cur];
      guard++;
    }
    revNodes.reverse();

    // Post-tighten continuous path with string-pulling (keeps any-angle precision)
    const tight: number[] = [revNodes[0]];
    let anchor = 0;
    while (anchor < revNodes.length - 1) {
      let far = anchor + 1;
      for (let i = revNodes.length - 1; i > anchor + 1; i--) {
        if (
          this.isSegmentFree(
            this.nodeX[revNodes[anchor]],
            this.nodeY[revNodes[anchor]],
            this.nodeX[revNodes[i]],
            this.nodeY[revNodes[i]]
          )
        ) {
          far = i;
          break;
        }
      }
      tight.push(revNodes[far]);
      anchor = far;
    }

    const cPath = new Float32Array(tight.length * 2);
    for (let i = 0; i < tight.length; i++) {
      cPath[i * 2] = this.nodeX[tight[i]];
      cPath[i * 2 + 1] = this.nodeY[tight[i]];
    }
    this.continuousPath = cPath;
    this.path = this.rasterizeContinuousPath(cPath);
  }

  /**
   * Projects continuous polyline onto valid 8-connected grid cells so the
   * shared SimulationEngine agent can step along it cleanly.
   */
  private rasterizeContinuousPath(cPath: Float32Array): number[] {
    if (cPath.length < 2) return [];
    const cells: number[] = [this.start];
    const segments: number[] = [0];
    const push = (cell: number, segment: number): void => {
      cells.push(cell);
      segments.push(segment);
    };
    this.pathSegment = segments;

    for (let i = 0; i < cPath.length - 2; i += 2) {
      const x0 = cPath[i];
      const y0 = cPath[i + 1];
      const x1 = cPath[i + 2];
      const y1 = cPath[i + 3];
      const dist = Math.hypot(x1 - x0, y1 - y0);
      const steps = Math.max(1, Math.ceil(dist * 3));

      for (let s = 1; s <= steps; s++) {
        const t = s / steps;
        const cx = Math.max(0, Math.min(this.grid.width - 1, Math.floor(x0 + (x1 - x0) * t)));
        const cy = Math.max(0, Math.min(this.grid.height - 1, Math.floor(y0 + (y1 - y0) * t)));
        const idx = this.grid.index(cx, cy);
        const last = cells[cells.length - 1];
        if (idx !== last && this.grid.isWalkable(idx)) {
          // Insert orthogonal bridge if diagonal step would cut a blocked corner
          const lx = this.grid.xOf(last);
          const ly = this.grid.yOf(last);
          if (Math.abs(cx - lx) === 1 && Math.abs(cy - ly) === 1) {
            if (!this.grid.isWalkableXY(cx, ly) || !this.grid.isWalkableXY(lx, cy)) {
              if (this.grid.isWalkableXY(cx, ly)) push(this.grid.index(cx, ly), i / 2);
              else if (this.grid.isWalkableXY(lx, cy)) push(this.grid.index(lx, cy), i / 2);
            }
          }
          push(idx, i / 2);
        }
      }
    }

    if (cells[cells.length - 1] !== this.goal && hasLineOfSight(this.grid, cells[cells.length - 1], this.goal)) {
      push(this.goal, Math.max(0, cPath.length / 2 - 2));
    }
    return cells;
  }

  private finalizeRound(): void {
    const visitsUsed = this.kdTree.nodeVisits - this.roundStartVisits;
    this.lastReplanMs = this.roundElapsedMs;
    this.totalPlanMs += this.roundElapsedMs;
    this.lastExpandedNodes = this.roundExpanded;
    this.totalExpandedNodes += this.roundExpanded;
    this.lastHeapOps = visitsUsed;
    this.totalHeapOps += visitsUsed;
    this.replanCount++;
  }

  getPath(): number[] {
    return this.path;
  }

  private computeContinuousLength(): number {
    if (!this.pathFound || this.continuousPath.length < 2) return Infinity;
    let total = 0;
    for (let i = 0; i < this.continuousPath.length - 2; i += 2) {
      total += Math.hypot(
        this.continuousPath[i + 2] - this.continuousPath[i],
        this.continuousPath[i + 3] - this.continuousPath[i + 1]
      );
    }
    return total;
  }

  getMetrics(): PlannerMetrics {
    const continuousLen = this.computeContinuousLength();
    const memoryBytesEstimate =
      this.cellStates.byteLength +
      this.nodeX.length * 32 +
      this.kdTree.memoryBytesEstimate;

    return {
      algorithm: this.id,
      lastReplanMs: this.lastReplanMs,
      totalPlanMs: this.totalPlanMs,
      lastExpandedNodes: this.lastExpandedNodes,
      totalExpandedNodes: this.totalExpandedNodes,
      lastHeapOps: this.lastHeapOps,
      totalHeapOps: this.totalHeapOps,
      replanCount: this.replanCount,
      pathLength: continuousLen,
      smoothedPathLength: continuousLen,
      pathFound: this.pathFound,
      openSetSize: this.nodeX.length,
      memoryBytesEstimate,
    };
  }

  getVisualState(): PlannerVisualState {
    return {
      cellStates: this.cellStates,
      path: this.path,
      smoothedPath: [],
      treeEdges: this.treeEdges,
      continuousPath: this.continuousPath,
    };
  }
}
