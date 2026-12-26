import { ALGORITHM_LIST } from '../algorithms';
import { CELL_DYNAMIC, CELL_EMPTY, CELL_STATIC } from '../core/grid';
import { lineCells } from '../core/line';
import type { AlgorithmId, HeuristicType } from '../core/types';
import { runAllBenchmarks, type BenchRow } from '../simulation/benchmark';
import {
  SimulationEngine,
  type ReplanHistoryPoint,
  type SideSnapshot,
  type SimulationSnapshot,
} from '../simulation/engine';
import {
  createScenario,
  SCENARIO_META,
  type ScenarioDefinition,
} from '../simulation/scenarios';
import { importFloorplanImage } from './floorplan';
import { GridCanvasRenderer } from './renderer';

type BrushTool = 'dynamic' | 'static' | 'erase' | 'start' | 'goal';

export class SandboxController {
  private readonly engine = new SimulationEngine();
  private readonly leftRenderer: GridCanvasRenderer;
  private readonly rightRenderer: GridCanvasRenderer;

  private isPlaying = false;
  private isWavePlaying = false;
  private speedTicksPerSec = 8;
  private showSmoothedPath = true;
  private brushTool: BrushTool = 'dynamic';
  private inflationRadius = 0;
  private currentScenarioId = 'u_trap';
  private customScenario: ScenarioDefinition | null = null;

  private isPointerDown = false;
  private activeEraseModifier = false;
  private lastBrushCell: [number, number] | null = null;
  private hoverCell: [number, number] | null = null;

  private lastFrameTime = 0;
  private animTime = 0;
  private tickAccumulator = 0;
  private lastBenchRows: BenchRow[] = [];

  // DOM references
  private readonly scenarioSelect = this.el<HTMLSelectElement>('scenario-select');
  private readonly leftAlgoSelect = this.el<HTMLSelectElement>('left-algo-select');
  private readonly rightAlgoSelect = this.el<HTMLSelectElement>('right-algo-select');
  private readonly heuristicSelect = this.el<HTMLSelectElement>('heuristic-select');
  private readonly tieBreakCheck = this.el<HTMLInputElement>('tie-break-check');
  private readonly smoothCheck = this.el<HTMLInputElement>('smooth-check');
  private readonly speedRange = this.el<HTMLInputElement>('speed-range');
  private readonly speedLabel = this.el<HTMLElement>('speed-label');
  private readonly inflationRange = this.el<HTMLInputElement>('inflation-range');
  private readonly inflationLabel = this.el<HTMLElement>('inflation-label');
  private readonly playBtn = this.el<HTMLButtonElement>('btn-play');
  private readonly stepBtn = this.el<HTMLButtonElement>('btn-step');
  private readonly waveBtn = this.el<HTMLButtonElement>('btn-wave');
  private readonly resetBtn = this.el<HTMLButtonElement>('btn-reset');
  private readonly benchBtn = this.el<HTMLButtonElement>('btn-bench');
  private readonly exportBtn = this.el<HTMLButtonElement>('btn-export');
  private readonly floorplanInput = this.el<HTMLInputElement>('floorplan-input');
  private readonly eventBanner = this.el<HTMLElement>('event-banner');
  private readonly scenarioDesc = this.el<HTMLElement>('scenario-desc');
  private readonly tickBadge = this.el<HTMLElement>('tick-badge');

  private readonly leftStatus = this.el<HTMLElement>('left-status');
  private readonly rightStatus = this.el<HTMLElement>('right-status');
  private readonly leftMetricsEl = this.el<HTMLElement>('left-metrics');
  private readonly rightMetricsEl = this.el<HTMLElement>('right-metrics');
  private readonly deltaSummaryEl = this.el<HTMLElement>('delta-summary');
  private readonly sparklineCanvas = this.el<HTMLCanvasElement>('sparkline-canvas');

  private readonly benchModal = this.el<HTMLElement>('bench-modal');
  private readonly benchBody = this.el<HTMLElement>('bench-body');
  private readonly closeModalBtn = this.el<HTMLButtonElement>('btn-close-modal');
  private readonly copyMdBtn = this.el<HTMLButtonElement>('btn-copy-md');

  constructor() {
    this.leftRenderer = new GridCanvasRenderer(this.el<HTMLCanvasElement>('canvas-left'));
    this.rightRenderer = new GridCanvasRenderer(this.el<HTMLCanvasElement>('canvas-right'));

    this.populateSelects();
    this.bindEvents();

    // Load default dramatic scenario: U-Trap Sudden Seal (A* vs D* Lite)
    this.engine.setAlgorithms('astar', 'dstar_lite');
    this.loadScenarioById('u_trap');

    this.lastFrameTime = performance.now();
    requestAnimationFrame((t) => this.loop(t));
  }

  private el<T extends HTMLElement>(id: string): T {
    const node = document.getElementById(id);
    if (!node) throw new Error(`Missing required DOM element #${id}`);
    return node as T;
  }

  private populateSelects(): void {
    this.scenarioSelect.innerHTML = SCENARIO_META.map(
      (s) => `<option value="${s.id}">${s.name}</option>`
    ).join('');

    const algoOpts = ALGORITHM_LIST.map(
      (a) => `<option value="${a.id}">${a.label}</option>`
    ).join('');
    this.leftAlgoSelect.innerHTML = algoOpts;
    this.rightAlgoSelect.innerHTML = algoOpts;

    this.leftAlgoSelect.value = 'astar';
    this.rightAlgoSelect.value = 'dstar_lite';
  }

  private bindEvents(): void {
    this.scenarioSelect.addEventListener('change', () => {
      this.loadScenarioById(this.scenarioSelect.value);
    });

    const onAlgoChange = (): void => {
      this.stopPlayback();
      this.engine.setAlgorithms(
        this.leftAlgoSelect.value as AlgorithmId,
        this.rightAlgoSelect.value as AlgorithmId
      );
      this.renderAndSync();
    };
    this.leftAlgoSelect.addEventListener('change', onAlgoChange);
    this.rightAlgoSelect.addEventListener('change', onAlgoChange);

    // 1-Click Showcase Matchups
    document.querySelectorAll<HTMLButtonElement>('[data-matchup]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.applyMatchupPreset(btn.dataset.matchup ?? 'dynamic_replan');
      });
    });

    const onHeuristicChange = (): void => {
      this.engine.setPlannerOptions({
        heuristic: this.heuristicSelect.value as HeuristicType,
        tieBreaking: this.tieBreakCheck.checked,
      });
      this.renderAndSync();
    };
    this.heuristicSelect.addEventListener('change', onHeuristicChange);
    this.tieBreakCheck.addEventListener('change', onHeuristicChange);

    this.smoothCheck.addEventListener('change', () => {
      this.showSmoothedPath = this.smoothCheck.checked;
      this.renderCanvasOnly();
    });

    this.speedRange.addEventListener('input', () => {
      this.speedTicksPerSec = Number(this.speedRange.value);
      this.speedLabel.textContent = `${this.speedTicksPerSec} 步/秒`;
    });

    this.inflationRange.addEventListener('input', () => {
      this.inflationRadius = Number(this.inflationRange.value);
      this.inflationLabel.textContent = `${this.inflationRadius} 格`;
      this.engine.setInflationRadius(this.inflationRadius);
      this.leftRenderer.invalidateStaticCache();
      this.rightRenderer.invalidateStaticCache();
      this.renderAndSync();
    });

    this.playBtn.addEventListener('click', () => {
      if (this.isPlaying) {
        this.stopPlayback();
      } else {
        const snap = this.engine.getSnapshot();
        if (snap.left.reachedGoal && snap.right.reachedGoal) {
          this.restartCurrentScenario();
        }
        this.isWavePlaying = false;
        this.isPlaying = true;
        this.tickAccumulator = 0;
        this.syncPlayButton();
      }
    });

    this.stepBtn.addEventListener('click', () => {
      this.stopPlayback();
      this.engine.stepTick();
      this.renderAndSync();
    });

    this.waveBtn.addEventListener('click', () => {
      this.stopPlayback();
      this.engine.startWaveAnimation();
      this.isWavePlaying = true;
      this.renderAndSync();
    });

    this.resetBtn.addEventListener('click', () => {
      this.restartCurrentScenario();
    });

    // In-Browser Benchmark Modal
    this.benchBtn.addEventListener('click', () => this.openBenchmarkModal());
    this.closeModalBtn.addEventListener('click', () => this.closeBenchmarkModal());
    this.benchModal.addEventListener('click', (e) => {
      if (e.target === this.benchModal) this.closeBenchmarkModal();
    });
    this.copyMdBtn.addEventListener('click', () => this.copyBenchmarkMarkdown());

    // One-Click High-Res Comparison PNG Export
    this.exportBtn.addEventListener('click', () => this.exportComparisonPng());

    // Brush tool buttons
    const toolButtons = document.querySelectorAll<HTMLButtonElement>('[data-tool]');
    toolButtons.forEach((btn) => {
      btn.addEventListener('click', () => {
        this.brushTool = btn.dataset.tool as BrushTool;
        toolButtons.forEach((b) => b.classList.toggle('active', b === btn));
      });
    });

    // Floorplan image upload
    this.floorplanInput.addEventListener('change', async () => {
      const file = this.floorplanInput.files?.[0];
      if (!file) return;
      try {
        this.stopPlayback();
        const custom = await importFloorplanImage(file, 80, 160);
        this.currentScenarioId = 'custom_floorplan';
        this.customScenario = custom;
        // Clear the dropdown, otherwise re-picking the scenario it still shows fires no event
        this.scenarioSelect.selectedIndex = -1;
        this.engine.loadScenario(custom, this.inflationRadius);
        this.leftRenderer.invalidateStaticCache();
        this.rightRenderer.invalidateStaticCache();
        this.renderAndSync();
      } catch (err) {
        this.eventBanner.textContent = `❌ 平面图导入失败：${String(err)}`;
      } finally {
        this.floorplanInput.value = '';
      }
    });

    this.bindCanvasPointer(this.el<HTMLCanvasElement>('canvas-left'), this.leftRenderer);
    this.bindCanvasPointer(this.el<HTMLCanvasElement>('canvas-right'), this.rightRenderer);

    const endStroke = (): void => {
      this.isPointerDown = false;
      this.lastBrushCell = null;
    };
    window.addEventListener('pointerup', endStroke);
    window.addEventListener('pointercancel', endStroke);

    window.addEventListener('resize', () => {
      this.renderCanvasOnly();
    });
  }

  private applyMatchupPreset(preset: string): void {
    this.stopPlayback();
    if (preset === 'jps_pruning') {
      this.leftAlgoSelect.value = 'dijkstra';
      this.rightAlgoSelect.value = 'jps';
      this.scenarioSelect.value = 'u_trap';
      this.engine.setAlgorithms('dijkstra', 'jps');
      this.loadScenarioById('u_trap');
      this.engine.startWaveAnimation();
      this.isWavePlaying = true;
    } else if (preset === 'discrete_vs_rrt') {
      this.leftAlgoSelect.value = 'dstar_lite';
      this.rightAlgoSelect.value = 'rrt_star';
      this.scenarioSelect.value = 'u_trap';
      this.engine.setAlgorithms('dstar_lite', 'rrt_star');
      this.loadScenarioById('u_trap');
      this.engine.startWaveAnimation();
      this.isWavePlaying = true;
    } else {
      // dynamic_replan: A* vs D* Lite on Floorplan
      this.leftAlgoSelect.value = 'astar';
      this.rightAlgoSelect.value = 'dstar_lite';
      this.scenarioSelect.value = 'floorplan';
      this.engine.setAlgorithms('astar', 'dstar_lite');
      this.loadScenarioById('floorplan');
      this.isPlaying = true;
      this.syncPlayButton();
    }
    this.renderAndSync();
  }

  private bindCanvasPointer(
    canvas: HTMLCanvasElement,
    renderer: GridCanvasRenderer
  ): void {
    canvas.addEventListener('contextmenu', (e) => e.preventDefault());

    canvas.addEventListener('pointerdown', (e) => {
      if (e.button !== 0 && e.button !== 2) return;
      const cell = renderer.clientToGrid(e.clientX, e.clientY);
      if (!cell) return;
      this.lastBrushCell = null;
      this.isPointerDown = true;
      this.activeEraseModifier = e.button === 2 || e.shiftKey;
      this.hoverCell = cell;
      this.applyBrushAt(cell[0], cell[1]);
    });

    canvas.addEventListener('pointermove', (e) => {
      const cell = renderer.clientToGrid(e.clientX, e.clientY);
      this.hoverCell = cell;
      if (!cell) {
        this.lastBrushCell = null;
      } else if (this.isPointerDown) {
        this.applyBrushAt(cell[0], cell[1]);
      }
    });

    canvas.addEventListener('pointerleave', () => {
      this.hoverCell = null;
      this.lastBrushCell = null;
    });
  }

  private applyBrushAt(x: number, y: number): void {
    // Pointer events are sparse on fast drags: fill in every cell since the previous one
    const [fromX, fromY] = this.lastBrushCell ?? [x, y];
    this.lastBrushCell = [x, y];
    const cells = lineCells(fromX, fromY, x, y);

    if (this.activeEraseModifier || this.brushTool === 'erase') {
      if (this.engine.applyUserCellEdits(cells, CELL_EMPTY)) {
        this.renderAndSync();
      }
      return;
    }

    if (this.brushTool === 'start') {
      if (this.engine.setStart(x, y)) this.renderAndSync();
      return;
    }

    if (this.brushTool === 'goal') {
      if (this.engine.setGoal(x, y)) this.renderAndSync();
      return;
    }

    const state = this.brushTool === 'static' ? CELL_STATIC : CELL_DYNAMIC;
    if (this.engine.applyUserCellEdits(cells, state)) {
      this.renderAndSync();
    }
  }

  private restartCurrentScenario(): void {
    if (this.currentScenarioId === 'custom_floorplan' && this.customScenario) {
      this.stopPlayback();
      this.engine.loadScenario(this.customScenario, this.inflationRadius);
      this.leftRenderer.invalidateStaticCache();
      this.rightRenderer.invalidateStaticCache();
      this.renderAndSync();
    } else {
      this.loadScenarioById(this.currentScenarioId);
    }
  }

  private loadScenarioById(id: string): void {
    this.isPlaying = false;
    this.isWavePlaying = false;
    this.currentScenarioId = id;
    this.customScenario = null;
    const scenario = createScenario(id);
    this.engine.loadScenario(scenario, this.inflationRadius);
    this.leftRenderer.invalidateStaticCache();
    this.rightRenderer.invalidateStaticCache();
    this.syncPlayButton();
    this.renderAndSync();
  }

  private stopPlayback(): void {
    this.isPlaying = false;
    this.isWavePlaying = false;
    this.syncPlayButton();
  }

  private syncPlayButton(): void {
    if (this.isPlaying) {
      this.playBtn.textContent = '⏸ 暂停仿真';
    } else {
      const snap = this.engine.getSnapshot();
      this.playBtn.textContent =
        snap.left.reachedGoal && snap.right.reachedGoal
          ? '🔄 重新播放'
          : '▶ 播放仿真';
    }
    this.playBtn.classList.toggle('primary-active', this.isPlaying);
  }

  private loop(now: number): void {
    const dt = Math.min(0.1, (now - this.lastFrameTime) / 1000);
    this.lastFrameTime = now;
    this.animTime += dt;

    let metricsDirty = false;

    if (this.isWavePlaying) {
      const done = this.engine.stepWaveAnimation(Math.max(5, this.speedTicksPerSec * 2));
      metricsDirty = true;
      if (done) {
        this.isWavePlaying = false;
      }
    } else if (this.isPlaying) {
      this.tickAccumulator += dt * this.speedTicksPerSec;
      while (this.tickAccumulator >= 1) {
        this.tickAccumulator -= 1;
        const cont = this.engine.stepTick();
        metricsDirty = true;
        if (!cont) {
          this.stopPlayback();
          break;
        }
      }
    }

    if (metricsDirty) {
      this.renderAndSync();
    } else {
      // Smooth continuous luminous path dash & beacon animation even while idle
      this.renderCanvasOnly();
    }

    requestAnimationFrame((t) => this.loop(t));
  }

  private renderCanvasOnly(): void {
    const snap = this.engine.getSnapshot();
    this.leftRenderer.render(snap.grid, snap.start, snap.goal, snap.left, {
      showSmoothedPath: this.showSmoothedPath,
      pathColor: '#22d3ee',
      agentColor: '#38bdf8',
      hoverCell: this.hoverCell,
      animTime: this.animTime,
    });

    this.rightRenderer.render(snap.grid, snap.start, snap.goal, snap.right, {
      showSmoothedPath: this.showSmoothedPath,
      pathColor: '#34d399',
      agentColor: '#10b981',
      hoverCell: this.hoverCell,
      animTime: this.animTime,
    });
  }

  private renderAndSync(): void {
    const snap = this.engine.getSnapshot();
    this.renderCanvasOnly();
    this.updateDashboard(snap);
    this.drawSparkline(snap.replanHistory);
  }

  private drawSparkline(history: ReadonlyArray<ReplanHistoryPoint>): void {
    const canvas = this.sparklineCanvas;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    if (history.length === 0) return;

    let maxVal = 1;
    for (let i = 0; i < history.length; i++) {
      if (history[i].leftExpanded > maxVal) maxVal = history[i].leftExpanded;
      if (history[i].rightExpanded > maxVal) maxVal = history[i].rightExpanded;
    }

    const slotW = w / Math.max(8, history.length);
    const barW = Math.max(2, slotW * 0.36);

    for (let i = 0; i < history.length; i++) {
      const pt = history[i];
      const baseX = i * slotW + 2;
      const lh = Math.max(2, (pt.leftExpanded / maxVal) * (h - 6));
      const rh = Math.max(2, (pt.rightExpanded / maxVal) * (h - 6));

      ctx.fillStyle = '#22d3ee';
      ctx.fillRect(baseX, h - lh, barW, lh);

      ctx.fillStyle = '#10b981';
      ctx.fillRect(baseX + barW + 1, h - rh, barW, rh);
    }
  }

  private updateDashboard(snap: SimulationSnapshot): void {
    this.tickBadge.textContent = `Tick ${snap.tick} · ${snap.grid.width}×${snap.grid.height}`;
    this.scenarioDesc.textContent = snap.scenarioDescription;
    this.eventBanner.textContent =
      snap.lastEventBanner ??
      '💡 提示：试试右上角 3 组「王牌对决」一键预设，或左键在画布上实时画墙触发双边重规划！';

    this.updateStatusPill(this.leftStatus, snap.left);
    this.updateStatusPill(this.rightStatus, snap.right);

    this.leftMetricsEl.innerHTML = this.formatMetricsHtml(
      snap.left.algorithmName,
      snap.left.metrics,
      'cyan'
    );
    this.rightMetricsEl.innerHTML = this.formatMetricsHtml(
      snap.right.algorithmName,
      snap.right.metrics,
      'emerald'
    );
    this.deltaSummaryEl.innerHTML = this.formatDeltaHtml(snap);
    this.syncPlayButton();
  }

  private updateStatusPill(el: HTMLElement, side: SideSnapshot): void {
    if (side.reachedGoal) {
      el.textContent = '已抵达目标';
      el.className = 'status-pill ok';
    } else if (side.metrics.pathFound) {
      el.textContent = '路径可行';
      el.className = 'status-pill active';
    } else {
      // Running out of samples does not prove that no path exists
      el.textContent =
        side.algorithmId === 'rrt_star' ? '采样未找到路径' : '无解 NO_PATH';
      el.className = 'status-pill err';
    }
  }

  private formatMetricsHtml(
    title: string,
    m: SimulationSnapshot['left']['metrics'],
    accent: 'cyan' | 'emerald'
  ): string {
    const pathText = Number.isFinite(m.pathLength) ? m.pathLength.toFixed(2) : 'NO_PATH';
    const smoothText = Number.isFinite(m.smoothedPathLength)
      ? m.smoothedPathLength.toFixed(2)
      : '—';
    const memKb = (m.memoryBytesEstimate / 1024).toFixed(1);
    const opsLabel = m.algorithm === 'rrt_star' ? 'KD-Tree 访问次' : '累计堆操作次数';
    const nodeLabel = m.algorithm === 'rrt_star' ? '本轮采样树节点' : '最近重算扩展节点';

    return `
      <div class="metric-card-header ${accent}">
        <span>${title}</span>
        <span class="sub-tag">重规划 ${m.replanCount} 次 · 内存 ${memKb} KB</span>
      </div>
      <div class="metric-grid">
        <div class="metric-item">
          <div class="metric-label">${nodeLabel}</div>
          <div class="metric-value highlight">${m.lastExpandedNodes.toLocaleString()}</div>
        </div>
        <div class="metric-item">
          <div class="metric-label">累计扩展节点</div>
          <div class="metric-value">${m.totalExpandedNodes.toLocaleString()}</div>
        </div>
        <div class="metric-item">
          <div class="metric-label">最近重算耗时</div>
          <div class="metric-value">${m.lastReplanMs.toFixed(3)} ms</div>
        </div>
        <div class="metric-item">
          <div class="metric-label">${opsLabel}</div>
          <div class="metric-value">${m.totalHeapOps.toLocaleString()}</div>
        </div>
        <div class="metric-item">
          <div class="metric-label">${m.algorithm === 'rrt_star' ? '连续路径长度' : '栅格路径长度'}</div>
          <div class="metric-value">${pathText}</div>
        </div>
        <div class="metric-item">
          <div class="metric-label">LOS 平滑长度</div>
          <div class="metric-value">${smoothText}</div>
        </div>
      </div>
    `;
  }

  private formatDeltaHtml(snap: SimulationSnapshot): string {
    const L = snap.left.metrics;
    const R = snap.right.metrics;

    const lastNodeDiff =
      L.lastExpandedNodes > 0
        ? ((L.lastExpandedNodes - R.lastExpandedNodes) / L.lastExpandedNodes) * 100
        : 0;
    const totalNodeDiff =
      L.totalExpandedNodes > 0
        ? ((L.totalExpandedNodes - R.totalExpandedNodes) / L.totalExpandedNodes) * 100
        : 0;
    const timeRatio = R.totalPlanMs > 1e-4 ? L.totalPlanMs / R.totalPlanMs : 1;

    const bothValid = Number.isFinite(L.pathLength) && Number.isFinite(R.pathLength);
    const hasRrt = L.algorithm === 'rrt_star' || R.algorithm === 'rrt_star';
    const costDiff = bothValid ? Math.abs(L.pathLength - R.pathLength) : NaN;

    let optimalityBadge = `<span class="opt-badge neutral">当前状态无有效双边路径</span>`;
    if (bothValid) {
      if (hasRrt) {
        const diffSigned = R.pathLength - L.pathLength;
        optimalityBadge = `<span class="opt-badge good">离散 vs 连续任意角路径差 ${diffSigned >= 0 ? '+' : ''}${diffSigned.toFixed(2)}</span>`;
      } else if (costDiff < 1e-4) {
        optimalityBadge = `<span class="opt-badge good">✓ 路径代价严格一致 (Δ=${costDiff.toFixed(4)})</span>`;
      } else {
        optimalityBadge = `<span class="opt-badge warn">Δ=${costDiff.toFixed(2)} (受启发式或不同步影响)</span>`;
      }
    }

    const lastBadgeClass = lastNodeDiff >= 0 ? 'gain' : 'loss';
    const totalBadgeClass = totalNodeDiff >= 0 ? 'gain' : 'loss';

    return `
      <div class="delta-title">⚡ 右侧相对左侧量化收益</div>
      <div class="delta-row">
        <span>本轮扩展节点</span>
        <strong class="${lastBadgeClass}">${
      lastNodeDiff >= 0
        ? `减少 ${lastNodeDiff.toFixed(1)}%`
        : `增加 ${Math.abs(lastNodeDiff).toFixed(1)}%`
    }</strong>
      </div>
      <div class="delta-row">
        <span>累计扩展节点</span>
        <strong class="${totalBadgeClass}">${
      totalNodeDiff >= 0
        ? `减少 ${totalNodeDiff.toFixed(1)}%`
        : `增加 ${Math.abs(totalNodeDiff).toFixed(1)}%`
    }</strong>
      </div>
      <div class="delta-row">
        <span>累计耗时对比</span>
        <strong>${timeRatio.toFixed(2)}×</strong>
      </div>
      <div class="delta-footer">${optimalityBadge}</div>
    `;
  }

  private openBenchmarkModal(): void {
    this.stopPlayback();
    this.benchModal.classList.add('open');
    this.benchModal.setAttribute('aria-hidden', 'false');
    this.benchBody.innerHTML = `<p style="color:#94a3b8">正在浏览器中实测 5 大算法 × 4 类动态场景，请稍候...</p>`;

    setTimeout(() => {
      const rows = runAllBenchmarks(true);
      this.lastBenchRows = rows;
      this.renderBenchmarkTable(rows);
    }, 30);
  }

  private closeBenchmarkModal(): void {
    this.benchModal.classList.remove('open');
    this.benchModal.setAttribute('aria-hidden', 'true');
  }

  private renderBenchmarkTable(rows: BenchRow[]): void {
    // Group max totalExpanded per scenario for normalized horizontal bars
    const maxByScenario = new Map<string, number>();
    for (const r of rows) {
      const prev = maxByScenario.get(r.scenario) ?? 1;
      if (r.totalExpanded > prev) maxByScenario.set(r.scenario, r.totalExpanded);
    }

    const bodyHtml = rows
      .map((r) => {
        const maxExp = maxByScenario.get(r.scenario) ?? 1;
        const pct = Math.max(2, Math.min(100, (r.totalExpanded / maxExp) * 100));
        const fillClass =
          r.algorithmId === 'rrt_star'
            ? 'rrt'
            : r.algorithmId === 'dijkstra'
            ? 'slow'
            : '';

        return `
          <tr>
            <td>${r.scenario} <span style="color:#64748b">(${r.gridSize})</span></td>
            <td><strong>${r.algorithm}</strong></td>
            <td>${r.initialMs.toFixed(2)} ms</td>
            <td>${r.avgReplanMs.toFixed(3)} ms</td>
            <td>${r.avgReplanExpanded.toFixed(1)}</td>
            <td class="bar-cell">
              <div>${r.totalExpanded.toLocaleString()}</div>
              <div class="bar-track"><div class="bar-fill ${fillClass}" style="width:${pct.toFixed(1)}%"></div></div>
            </td>
            <td>${r.totalHeapOps.toLocaleString()}</td>
            <td>${Number.isFinite(r.finalPathLen) ? r.finalPathLen.toFixed(2) : 'NO_PATH'}</td>
          </tr>
        `;
      })
      .join('');

    this.benchBody.innerHTML = `
      <table class="bench-table">
        <thead>
          <tr>
            <th>动态场景</th>
            <th>算法</th>
            <th>首次耗时</th>
            <th>均次重算耗时</th>
            <th>均次重算节点</th>
            <th>累计扩展节点对比</th>
            <th>堆操作 / KD访问</th>
            <th>剩余路径</th>
          </tr>
        </thead>
        <tbody>${bodyHtml}</tbody>
      </table>
    `;
  }

  private copyBenchmarkMarkdown(): void {
    if (this.lastBenchRows.length === 0) return;
    const lines = [
      '| 场景 | 尺寸 | 算法 | 首次耗时(ms) | 均次重算(ms) | 均次重算节点 | 累计扩展节点 | 操作/访问次数 | 剩余路径 |',
      '| :--- | :---: | :--- | ---: | ---: | ---: | ---: | ---: | ---: |',
      ...this.lastBenchRows.map(
        (r) =>
          `| ${r.scenario} | ${r.gridSize} | ${r.algorithm} | ${r.initialMs.toFixed(3)} | ${r.avgReplanMs.toFixed(3)} | ${r.avgReplanExpanded.toFixed(1)} | ${r.totalExpanded} | ${r.totalHeapOps} | ${Number.isFinite(r.finalPathLen) ? r.finalPathLen.toFixed(2) : 'NO_PATH'} |`
      ),
    ];
    navigator.clipboard
      ?.writeText(lines.join('\n'))
      .then(() => {
        this.copyMdBtn.textContent = '✅ 已复制 Markdown';
        setTimeout(() => (this.copyMdBtn.textContent = '📋 复制 Markdown 表格'), 1800);
      })
      .catch(() => {});
  }

  /**
   * Composites both canvases + scenario/metric summary into a clean 1600×780 PNG
   * ready to embed directly into README or Canvas PDF reports!
   */
  private exportComparisonPng(): void {
    const snap = this.engine.getSnapshot();
    const out = document.createElement('canvas');
    out.width = 1600;
    out.height = 780;
    const ctx = out.getContext('2d');
    if (!ctx) return;

    // Background
    ctx.fillStyle = '#070c18';
    ctx.fillRect(0, 0, out.width, out.height);

    // Header
    ctx.fillStyle = '#f1f5f9';
    ctx.font = 'bold 26px "Segoe UI", "PingFang SC", sans-serif';
    ctx.fillText(`DynamicPathSandbox — ${snap.scenarioName} (Tick ${snap.tick})`, 32, 46);

    ctx.fillStyle = '#94a3b8';
    ctx.font = '15px "Segoe UI", "PingFang SC", sans-serif';
    ctx.fillText(
      `Grid ${snap.grid.width}×${snap.grid.height} · Inflation Radius: ${snap.grid.inflationRadius} · ${snap.left.algorithmName} vs. ${snap.right.algorithmName}`,
      32,
      74
    );

    // Left & Right Canvas Panels
    const leftC = this.leftRenderer.getCanvasElement();
    const rightC = this.rightRenderer.getCanvasElement();

    const drawFramed = (
      src: HTMLCanvasElement,
      x: number,
      y: number,
      w: number,
      h: number,
      title: string,
      accent: string
    ): void => {
      ctx.fillStyle = '#0f172a';
      ctx.fillRect(x, y, w, h);
      ctx.strokeStyle = accent;
      ctx.lineWidth = 2;
      ctx.strokeRect(x, y, w, h);
      ctx.fillStyle = accent;
      ctx.font = 'bold 18px "Segoe UI", "PingFang SC", sans-serif';
      ctx.fillText(title, x + 14, y + 28);
      // Fit inside the frame without stretching
      const scale = Math.min((w - 16) / src.width, (h - 48) / src.height);
      const dw = src.width * scale;
      const dh = src.height * scale;
      ctx.drawImage(src, x + (w - dw) / 2, y + 40 + (h - 48 - dh) / 2, dw, dh);
    };

    drawFramed(leftC, 32, 96, 756, 510, `LEFT: ${snap.left.algorithmName}`, '#22d3ee');
    drawFramed(rightC, 812, 96, 756, 510, `RIGHT: ${snap.right.algorithmName}`, '#10b981');

    // Bottom Quantitative Summary Strip
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(32, 626, 1536, 126);
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.3)';
    ctx.strokeRect(32, 626, 1536, 126);

    const L = snap.left.metrics;
    const R = snap.right.metrics;
    const pct =
      L.totalExpandedNodes > 0
        ? (((L.totalExpandedNodes - R.totalExpandedNodes) / L.totalExpandedNodes) * 100).toFixed(1)
        : '0.0';

    ctx.fillStyle = '#22d3ee';
    ctx.font = 'bold 18px ui-monospace, Consolas, monospace';
    ctx.fillText(
      `LEFT  | Last Exp: ${L.lastExpandedNodes} | Total Exp: ${L.totalExpandedNodes} | Last: ${L.lastReplanMs.toFixed(3)} ms | Path: ${Number.isFinite(L.pathLength) ? L.pathLength.toFixed(2) : 'NO_PATH'}`,
      54,
      668
    );

    ctx.fillStyle = '#34d399';
    ctx.fillText(
      `RIGHT | Last Exp: ${R.lastExpandedNodes} | Total Exp: ${R.totalExpandedNodes} | Last: ${R.lastReplanMs.toFixed(3)} ms | Path: ${Number.isFinite(R.pathLength) ? R.pathLength.toFixed(2) : 'NO_PATH'}`,
      54,
      704
    );

    ctx.fillStyle = '#fde68a';
    ctx.font = 'bold 19px "Segoe UI", "PingFang SC", sans-serif';
    ctx.fillText(`⚡ 右侧相对左侧累计扩展节点变化：${Number(pct) >= 0 ? '减少 ' + pct + '%' : '增加 ' + Math.abs(Number(pct)) + '%'}`, 54, 738);

    const link = document.createElement('a');
    link.download = `DynamicPathSandbox_${snap.scenarioId}_tick${snap.tick}.png`;
    link.href = out.toDataURL('image/png');
    link.click();

    this.eventBanner.textContent = `📸 已导出高清对比报告图：${link.download}`;
  }
}
