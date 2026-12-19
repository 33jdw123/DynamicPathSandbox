import { CELL_DYNAMIC, CELL_EMPTY, CELL_STATIC, GridMap } from '../core/grid';

export interface PatrolObstacle {
  id: string;
  /** Waypoints in grid coordinates (x, y) */
  waypoints: ReadonlyArray<readonly [number, number]>;
  /** Size in cells (1 = 1x1, 2 = 2x2) */
  size: number;
  /** Move 1 cell every `period` ticks */
  period: number;
}

export interface ScriptedMapEvent {
  /** Simulation tick at which this event triggers */
  tick: number;
  label: string;
  /** Cells to update: [x, y, cellState] */
  updates: ReadonlyArray<readonly [number, number, number]>;
}

export interface ScenarioDefinition {
  id: string;
  name: string;
  description: string;
  grid: GridMap;
  start: number;
  goal: number;
  patrols: PatrolObstacle[];
  events: ScriptedMapEvent[];
}

function fillRect(
  grid: GridMap,
  x0: number,
  y0: number,
  x1: number,
  y1: number,
  state = CELL_STATIC
): void {
  const updates: Array<[number, number]> = [];
  for (let y = Math.max(0, y0); y <= Math.min(grid.height - 1, y1); y++) {
    for (let x = Math.max(0, x0); x <= Math.min(grid.width - 1, x1); x++) {
      updates.push([grid.index(x, y), state]);
    }
  }
  grid.setCells(updates);
}

/**
 * Scenario 1: U-Shaped Trap Sudden Seal
 * The agent travels smoothly into a deep U-corridor toward an open exit;
 * right before exiting, dynamic walls slam the gate shut, forcing a dramatic U-turn.
 */
export function buildUTrapScenario(): ScenarioDefinition {
  const w = 56;
  const h = 36;
  const grid = new GridMap(w, h);

  // Outer frame
  fillRect(grid, 0, 0, w - 1, 0);
  fillRect(grid, 0, h - 1, w - 1, h - 1);
  fillRect(grid, 0, 0, 0, h - 1);
  fillRect(grid, w - 1, 0, w - 1, h - 1);

  // Deep U-shaped wall enclosing the center
  fillRect(grid, 14, 7, 40, 8);   // Top bar
  fillRect(grid, 14, 27, 40, 28); // Bottom bar
  fillRect(grid, 39, 8, 40, 14);  // Upper-right lip
  fillRect(grid, 39, 21, 40, 27); // Lower-right lip
  // Gap at x=39..40, y=15..20 is initially OPEN!

  // Additional baffles outside so detour is interesting
  fillRect(grid, 7, 13, 8, 23);
  fillRect(grid, 22, 1, 23, 4);
  fillRect(grid, 22, 31, 23, 34);
  fillRect(grid, 46, 11, 47, 25);

  const start = grid.index(18, 17);
  const goal = grid.index(51, 17);

  // At tick 15, right as agent approaches the gap, slam x=39..40, y=15..20 shut!
  const sealUpdates: Array<[number, number, number]> = [];
  for (let y = 15; y <= 20; y++) {
    sealUpdates.push([39, y, CELL_DYNAMIC]);
    sealUpdates.push([40, y, CELL_DYNAMIC]);
  }

  return {
    id: 'u_trap',
    name: 'U 型陷阱突发封口',
    description:
      '智能体沿最优直线接近 U 型槽出口时，前方闸门突然关闭，展示 D* Lite 局部增量修复与全量重搜的差距。',
    grid,
    start,
    goal,
    patrols: [],
    events: [
      {
        tick: 15,
        label: '出口闸门突发封死！',
        updates: sealUpdates,
      },
    ],
  };
}

/**
 * Scenario 2: Corridor Collapse & Gate Re-opening
 * Multi-corridor facility where the main expressway collapses mid-run
 * and a previously sealed shortcut opens later.
 */
export function buildCorridorCollapseScenario(): ScenarioDefinition {
  const w = 60;
  const h = 40;
  const grid = new GridMap(w, h);

  // Outer border
  fillRect(grid, 0, 0, w - 1, 0);
  fillRect(grid, 0, h - 1, w - 1, h - 1);
  fillRect(grid, 0, 0, 0, h - 1);
  fillRect(grid, w - 1, 0, w - 1, h - 1);

  // Horizontal corridor dividers
  fillRect(grid, 8, 12, 51, 13);
  fillRect(grid, 8, 26, 51, 27);

  // Vertical bulkheads with narrow doorways
  for (const vx of [18, 30, 42]) {
    fillRect(grid, vx, 1, vx, 11);
    fillRect(grid, vx, 14, vx, 25);
    fillRect(grid, vx, 28, vx, 38);

    // Cut doorways
    fillRect(grid, vx, 5, vx, 7, CELL_EMPTY);
    fillRect(grid, vx, 18, vx, 20, CELL_EMPTY);
    fillRect(grid, vx, 32, vx, 34, CELL_EMPTY);
  }

  // Cut vertical cross-passages between corridors
  for (const gx of [12, 24, 36, 48]) {
    fillRect(grid, gx, 12, gx + 1, 13, CELL_EMPTY);
    fillRect(grid, gx, 26, gx + 1, 27, CELL_EMPTY);
  }

  // Initially block upper bypass at x=30, y=5..7 with dynamic rubble
  fillRect(grid, 30, 5, 30, 7, CELL_DYNAMIC);

  const start = grid.index(4, 19);
  const goal = grid.index(55, 19);

  return {
    id: 'corridor_collapse',
    name: '长廊塌方与通道重开',
    description:
      '主干走廊在中途两次突发塌方封路，同时上方备用通道清理畅通，全面检验增删障碍时的增量重规划能力。',
    grid,
    start,
    goal,
    patrols: [],
    events: [
      {
        tick: 12,
        label: '中央主通道 1 号闸口塌方！',
        updates: [
          [30, 18, CELL_DYNAMIC],
          [30, 19, CELL_DYNAMIC],
          [30, 20, CELL_DYNAMIC],
        ],
      },
      {
        tick: 24,
        label: '下层走廊塌方，上层通道清理重开！',
        updates: [
          [42, 32, CELL_DYNAMIC],
          [42, 33, CELL_DYNAMIC],
          [42, 34, CELL_DYNAMIC],
          [30, 5, CELL_EMPTY],
          [30, 6, CELL_EMPTY],
          [30, 7, CELL_EMPTY],
        ],
      },
    ],
  };
}

/**
 * Scenario 3: Dynamic Crowd / Moving Obstacles Hall
 * Open hall with structural columns and 7 patrolling dynamic obstacles.
 */
export function buildDynamicCrowdScenario(): ScenarioDefinition {
  const w = 56;
  const h = 36;
  const grid = new GridMap(w, h);

  // Outer border
  fillRect(grid, 0, 0, w - 1, 0);
  fillRect(grid, 0, h - 1, w - 1, h - 1);
  fillRect(grid, 0, 0, 0, h - 1);
  fillRect(grid, w - 1, 0, w - 1, h - 1);

  // Structural hall columns
  const pillars: Array<[number, number]> = [
    [14, 9], [14, 24],
    [27, 9], [27, 24],
    [40, 9], [40, 24],
  ];
  for (const [px, py] of pillars) {
    fillRect(grid, px, py, px + 2, py + 2);
  }

  const start = grid.index(4, 18);
  const goal = grid.index(51, 18);

  const patrols: PatrolObstacle[] = [
    { id: 'p1', waypoints: [[11, 5], [11, 30]], size: 2, period: 1 },
    { id: 'p2', waypoints: [[20, 30], [20, 5]], size: 2, period: 1 },
    { id: 'p3', waypoints: [[25, 16], [35, 16]], size: 2, period: 1 },
    { id: 'p4', waypoints: [[33, 5], [33, 30]], size: 2, period: 1 },
    { id: 'p5', waypoints: [[45, 29], [45, 6]], size: 2, period: 1 },
    { id: 'p6', waypoints: [[17, 19], [38, 19]], size: 1, period: 1 },
  ];

  return {
    id: 'dynamic_crowd',
    name: '动态人群穿行大厅',
    description:
      '多个巡逻移动障碍物在开放柱厅中高频穿梭，每帧持续触发双边实时重规划竞速。',
    grid,
    start,
    goal,
    patrols,
    events: [],
  };
}

/**
 * Scenario 4: Built-in Architectural Floorplan (Academic Building Wing)
 * Realistic rooms, corridors, doorways, and a fire-door closure event.
 */
export function buildFloorplanScenario(scale = 1): ScenarioDefinition {
  const w = Math.round(76 * scale);
  const h = Math.round(50 * scale);
  const grid = new GridMap(w, h);

  const s = (v: number): number => Math.round(v * scale);

  // Exterior walls
  fillRect(grid, 0, 0, w - 1, s(1));
  fillRect(grid, 0, h - 1 - s(1), w - 1, h - 1);
  fillRect(grid, 0, 0, s(1), h - 1);
  fillRect(grid, w - 1 - s(1), 0, w - 1, h - 1);

  // Main central hallway walls (top and bottom wings)
  fillRect(grid, s(2), s(19), w - 1 - s(2), s(19));
  fillRect(grid, s(2), s(30), w - 1 - s(2), s(30));

  // North wing lecture rooms & labs
  for (const rx of [16, 30, 45, 60]) {
    fillRect(grid, s(rx), s(2), s(rx), s(19));
  }
  // South wing offices & atrium
  for (const rx of [18, 34, 52]) {
    fillRect(grid, s(rx), s(30), s(rx), h - 1 - s(2));
  }

  // Interior partition in central atrium
  fillRect(grid, s(33), s(22), s(42), s(27));
  fillRect(grid, s(35), s(24), s(40), s(25), CELL_EMPTY);

  // Cut north room doors onto hallway & interconnecting doors
  for (const dx of [9, 23, 37, 52, 67]) {
    fillRect(grid, s(dx), s(19), s(dx + 2), s(19), CELL_EMPTY);
  }
  for (const ry of [8, 10]) {
    fillRect(grid, s(16), s(ry), s(16), s(ry + 1), CELL_EMPTY);
    fillRect(grid, s(30), s(ry), s(30), s(ry + 1), CELL_EMPTY);
    fillRect(grid, s(45), s(ry), s(45), s(ry + 1), CELL_EMPTY);
    fillRect(grid, s(60), s(ry), s(60), s(ry + 1), CELL_EMPTY);
  }

  // Cut south room doors onto hallway & interconnecting doors
  for (const dx of [10, 26, 43, 62]) {
    fillRect(grid, s(dx), s(30), s(dx + 2), s(30), CELL_EMPTY);
  }
  for (const rx of [18, 34, 52]) {
    fillRect(grid, s(rx), s(39), s(rx), s(41), CELL_EMPTY);
  }

  // Desks/furniture obstacles inside rooms
  fillRect(grid, s(6), s(6), s(11), s(8));
  fillRect(grid, s(20), s(6), s(25), s(8));
  fillRect(grid, s(49), s(12), s(55), s(14));
  fillRect(grid, s(22), s(36), s(28), s(38));
  fillRect(grid, s(56), s(36), s(64), s(38));

  const start = grid.index(s(5), s(13));
  const goal = grid.index(s(69), s(43));

  // Fire door closes across main central hallway at x=45
  const fireDoor: Array<[number, number, number]> = [];
  for (let y = s(20); y <= s(29); y++) {
    fireDoor.push([s(45), y, CELL_DYNAMIC]);
  }

  return {
    id: 'floorplan',
    name: '建筑平面图（含防火门闭锁）',
    description:
      '教学楼双翼平面图：中庭防火门突发关闭，迫使机器人绕行北翼或南翼连廊；可配合「膨胀半径」滑块测试 C-Space 安全通行。',
    grid,
    start,
    goal,
    patrols: [
      {
        id: 'guard1',
        waypoints: [
          [s(22), s(24)],
          [s(30), s(24)],
        ],
        size: Math.max(1, Math.round(scale)),
        period: 2,
      },
    ],
    events: [
      {
        tick: 22,
        label: '中央走廊防火门关闭！',
        updates: fireDoor,
      },
    ],
  };
}

export const SCENARIO_META: ReadonlyArray<{ id: string; name: string }> = [
  { id: 'u_trap', name: '1. U 型陷阱突发封口' },
  { id: 'corridor_collapse', name: '2. 长廊塌方与通道重开' },
  { id: 'dynamic_crowd', name: '3. 动态人群穿行大厅' },
  { id: 'floorplan', name: '4. 建筑平面图（防火门闭锁）' },
];

export function createScenario(id: string): ScenarioDefinition {
  switch (id) {
    case 'corridor_collapse':
      return buildCorridorCollapseScenario();
    case 'dynamic_crowd':
      return buildDynamicCrowdScenario();
    case 'floorplan':
      return buildFloorplanScenario(1);
    case 'u_trap':
    default:
      return buildUTrapScenario();
  }
}
