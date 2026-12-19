import { createPlanner } from '../algorithms';
import { CELL_DYNAMIC, CELL_EMPTY, GridMap } from '../core/grid';
import type {
  AlgorithmId,
  IPathPlanner,
  PlannerMetrics,
  PlannerOptions,
  PlannerVisualState,
} from '../core/types';
import type { PatrolObstacle, ScenarioDefinition } from './scenarios';

export interface ReplanHistoryPoint {
  tick: number;
  leftExpanded: number;
  rightExpanded: number;
  leftMs: number;
  rightMs: number;
}

export interface SideSnapshot {
  algorithmId: AlgorithmId;
  algorithmName: string;
  agentPos: number;
  trail: ReadonlyArray<number>;
  reachedGoal: boolean;
  metrics: PlannerMetrics;
  visual: PlannerVisualState;
}

export interface SimulationSnapshot {
  tick: number;
  scenarioId: string;
  scenarioName: string;
  scenarioDescription: string;
  grid: GridMap;
  start: number;
  goal: number;
  left: SideSnapshot;
  right: SideSnapshot;
  replanHistory: ReadonlyArray<ReplanHistoryPoint>;
  lastEventBanner: string | null;
  isWaveAnimating: boolean;
}

interface PatrolRuntime {
  def: PatrolObstacle;
  wpIdx: number;
  x: number;
  y: number;
  occupied: number[];
}

/**
 * Synchronized dual-planner simulation engine.
 * Shares one GridMap and dispatches every scripted, patrol, or user-drawn map mutation
 * identically to both the left and right path planners.
 */
export class SimulationEngine {
  private scenario!: ScenarioDefinition;
  private grid!: GridMap;
  private start = 0;
  private goal = 0;

  private leftId: AlgorithmId = 'astar';
  private rightId: AlgorithmId = 'dstar_lite';
  private leftPlanner!: IPathPlanner;
  private rightPlanner!: IPathPlanner;
  private leftAgent = 0;
  private rightAgent = 0;
  private leftTrail: number[] = [];
  private rightTrail: number[] = [];
  private replanHistory: ReplanHistoryPoint[] = [];

  private options: PlannerOptions = {
    heuristic: 'octile',
    tieBreaking: false,
  };

  private tick = 0;
  private patrols: PatrolRuntime[] = [];
  private lastEventBanner: string | null = null;
  private waveAnimating = false;

  loadScenario(scenario: ScenarioDefinition, inflationRadius = 0): void {
    this.scenario = scenario;
    this.grid = scenario.grid.clone();
    if (inflationRadius > 0) {
      this.grid.setInflationRadius(inflationRadius);
    }
    this.start = scenario.start;
    this.goal = scenario.goal;
    this.leftAgent = this.start;
    this.rightAgent = this.start;
    this.leftTrail = [this.start];
    this.rightTrail = [this.start];
    this.replanHistory = [];
    this.tick = 0;
    this.lastEventBanner = null;
    this.waveAnimating = false;

    this.initPatrols();
    this.rebuildPlanners(true);
  }

  private initPatrols(): void {
    this.patrols = this.scenario.patrols.map((def) => ({
      def,
      wpIdx: 0,
      x: def.waypoints[0][0],
      y: def.waypoints[0][1],
      occupied: [],
    }));

    const initUpdates: Array<[number, number]> = [];
    for (const p of this.patrols) {
      this.collectPatrolFootprint(p, initUpdates);
    }
    if (initUpdates.length > 0) {
      this.grid.setCells(initUpdates);
    }
  }

  private collectPatrolFootprint(
    p: PatrolRuntime,
    out: Array<[number, number]>
  ): void {
    for (const oldIdx of p.occupied) {
      if (this.grid.rawCells[oldIdx] === CELL_DYNAMIC) {
        out.push([oldIdx, CELL_EMPTY]);
      }
    }
    p.occupied = [];

    for (let dy = 0; dy < p.def.size; dy++) {
      for (let dx = 0; dx < p.def.size; dx++) {
        const cx = p.x + dx;
        const cy = p.y + dy;
        if (!this.grid.inBounds(cx, cy)) continue;
        const idx = this.grid.index(cx, cy);
        if (
          idx === this.start ||
          idx === this.goal ||
          idx === this.leftAgent ||
          idx === this.rightAgent
        ) {
          continue;
        }
        p.occupied.push(idx);
        out.push([idx, CELL_DYNAMIC]);
      }
    }
  }

  private recordReplanSample(): void {
    const lm = this.leftPlanner.getMetrics();
    const rm = this.rightPlanner.getMetrics();
    this.replanHistory.push({
      tick: this.tick,
      leftExpanded: lm.lastExpandedNodes,
      rightExpanded: rm.lastExpandedNodes,
      leftMs: lm.lastReplanMs,
      rightMs: rm.lastReplanMs,
    });
    if (this.replanHistory.length > 28) {
      this.replanHistory.shift();
    }
  }

  private rebuildPlanners(solveImmediately: boolean): void {
    this.leftPlanner = createPlanner(this.leftId);
    this.rightPlanner = createPlanner(this.rightId);

    this.leftPlanner.init(this.grid, this.leftAgent, this.goal, this.options);
    this.rightPlanner.init(this.grid, this.rightAgent, this.goal, this.options);
    this.replanHistory = [];

    if (solveImmediately) {
      this.leftPlanner.solve();
      this.rightPlanner.solve();
      this.waveAnimating = false;
      this.recordReplanSample();
    } else {
      this.waveAnimating = true;
    }
  }

  setAlgorithms(leftId: AlgorithmId, rightId: AlgorithmId): void {
    this.leftId = leftId;
    this.rightId = rightId;
    if (this.grid) {
      this.rebuildPlanners(true);
    }
  }

  setPlannerOptions(options: PlannerOptions): void {
    this.options = {
      heuristic: options.heuristic ?? this.options.heuristic,
      tieBreaking: options.tieBreaking ?? this.options.tieBreaking,
    };
    if (this.grid) {
      this.rebuildPlanners(true);
    }
  }

  setInflationRadius(radius: number): void {
    if (!this.grid) return;
    const changed = this.grid.setInflationRadius(radius);
    if (changed.length > 0) {
      this.waveAnimating = false;
      this.leftPlanner.onCellsChanged(changed, this.leftAgent);
      this.rightPlanner.onCellsChanged(changed, this.rightAgent);
      this.recordReplanSample();
    }
  }

  startWaveAnimation(): void {
    this.leftAgent = this.start;
    this.rightAgent = this.start;
    this.leftTrail = [this.start];
    this.rightTrail = [this.start];
    this.tick = 0;
    this.lastEventBanner = '🔍 正在同步慢放双算法搜索波前 / 采样树生长过程...';
    this.rebuildPlanners(false);
  }

  stepWaveAnimation(expansionsPerFrame = 8): boolean {
    if (!this.waveAnimating) return true;
    const leftDone = this.leftPlanner.step(expansionsPerFrame);
    const rightDone = this.rightPlanner.step(expansionsPerFrame);
    if (leftDone && rightDone) {
      this.waveAnimating = false;
      this.recordReplanSample();
      this.lastEventBanner = '✅ 初始探索完成！点击「播放仿真」或在地图上直接画墙触发实时重规划';
      return true;
    }
    return false;
  }

  applyUserCellEdit(x: number, y: number, cellState: number): boolean {
    if (!this.grid || !this.grid.inBounds(x, y)) return false;
    const idx = this.grid.index(x, y);
    if (
      idx === this.start ||
      idx === this.goal ||
      idx === this.leftAgent ||
      idx === this.rightAgent
    ) {
      return false;
    }
    const changed = this.grid.setCell(idx, cellState);
    if (changed.length === 0) return false;

    this.waveAnimating = false;
    this.leftPlanner.onCellsChanged(changed, this.leftAgent);
    this.rightPlanner.onCellsChanged(changed, this.rightAgent);
    this.recordReplanSample();
    this.lastEventBanner =
      cellState === CELL_EMPTY
        ? `🧹 已擦除 (${x}, ${y}) 处障碍并触发双边实时重规划`
        : `🧱 已在 (${x}, ${y}) 添加障碍并触发双边实时重规划`;
    return true;
  }

  setStart(x: number, y: number): boolean {
    if (!this.grid || !this.grid.inBounds(x, y)) return false;
    const idx = this.grid.index(x, y);
    if (!this.grid.isWalkable(idx) || idx === this.goal) return false;
    this.start = idx;
    this.leftAgent = idx;
    this.rightAgent = idx;
    this.leftTrail = [idx];
    this.rightTrail = [idx];
    this.tick = 0;
    this.rebuildPlanners(true);
    this.lastEventBanner = `🟢 起点已移至 (${x}, ${y})`;
    return true;
  }

  setGoal(x: number, y: number): boolean {
    if (!this.grid || !this.grid.inBounds(x, y)) return false;
    const idx = this.grid.index(x, y);
    if (!this.grid.isWalkable(idx) || idx === this.start) return false;
    this.goal = idx;
    this.rebuildPlanners(true);
    this.lastEventBanner = `🎯 终点已移至 (${x}, ${y})`;
    return true;
  }

  stepTick(): boolean {
    if (!this.grid) return false;

    if (this.waveAnimating) {
      this.leftPlanner.solve();
      this.rightPlanner.solve();
      this.waveAnimating = false;
      this.recordReplanSample();
    }

    if (this.leftAgent === this.goal && this.rightAgent === this.goal) {
      return false;
    }

    this.tick++;

    if (this.leftAgent !== this.goal) {
      const lp = this.leftPlanner.getPath();
      if (lp.length > 1 && this.grid.isWalkable(lp[1])) {
        this.leftAgent = lp[1];
        this.leftTrail.push(lp[1]);
      }
    }
    if (this.rightAgent !== this.goal) {
      const rp = this.rightPlanner.getPath();
      if (rp.length > 1 && this.grid.isWalkable(rp[1])) {
        this.rightAgent = rp[1];
        this.rightTrail.push(rp[1]);
      }
    }

    const updates: Array<[number, number]> = [];

    for (const ev of this.scenario.events) {
      if (ev.tick === this.tick) {
        this.lastEventBanner = `⚡ Tick ${this.tick}：${ev.label}`;
        for (const [x, y, state] of ev.updates) {
          if (!this.grid.inBounds(x, y)) continue;
          const idx = this.grid.index(x, y);
          if (idx === this.leftAgent || idx === this.rightAgent || idx === this.goal) {
            continue;
          }
          updates.push([idx, state]);
        }
      }
    }

    for (const p of this.patrols) {
      if (this.tick % p.def.period !== 0) continue;
      const target = p.def.waypoints[p.wpIdx];
      if (p.x === target[0] && p.y === target[1]) {
        p.wpIdx = (p.wpIdx + 1) % p.def.waypoints.length;
      }
      const nextWp = p.def.waypoints[p.wpIdx];
      p.x += Math.sign(nextWp[0] - p.x);
      p.y += Math.sign(nextWp[1] - p.y);
      this.collectPatrolFootprint(p, updates);
    }

    const changed = updates.length > 0 ? this.grid.setCells(updates) : [];

    this.leftPlanner.onCellsChanged(changed, this.leftAgent);
    this.rightPlanner.onCellsChanged(changed, this.rightAgent);

    if (changed.length > 0) {
      this.recordReplanSample();
    }

    if (this.leftAgent === this.goal && this.rightAgent === this.goal) {
      this.lastEventBanner = `🏁 Tick ${this.tick}：双边智能体均已抵达终点！`;
      return false;
    }
    return true;
  }

  getSnapshot(): SimulationSnapshot {
    return {
      tick: this.tick,
      scenarioId: this.scenario.id,
      scenarioName: this.scenario.name,
      scenarioDescription: this.scenario.description,
      grid: this.grid,
      start: this.start,
      goal: this.goal,
      left: {
        algorithmId: this.leftId,
        algorithmName: this.leftPlanner.name,
        agentPos: this.leftAgent,
        trail: this.leftTrail,
        reachedGoal: this.leftAgent === this.goal,
        metrics: this.leftPlanner.getMetrics(),
        visual: this.leftPlanner.getVisualState(),
      },
      right: {
        algorithmId: this.rightId,
        algorithmName: this.rightPlanner.name,
        agentPos: this.rightAgent,
        trail: this.rightTrail,
        reachedGoal: this.rightAgent === this.goal,
        metrics: this.rightPlanner.getMetrics(),
        visual: this.rightPlanner.getVisualState(),
      },
      replanHistory: this.replanHistory,
      lastEventBanner: this.lastEventBanner,
      isWaveAnimating: this.waveAnimating,
    };
  }
}
