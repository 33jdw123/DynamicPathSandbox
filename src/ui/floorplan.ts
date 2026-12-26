import { GridMap } from '../core/grid';
import type { ScenarioDefinition } from '../simulation/scenarios';

/**
 * Loads a user-selected architectural floorplan image into a binary GridMap,
 * downsampling to a balanced resolution and picking reachable start/goal points
 * inside the largest connected free component.
 */
export async function importFloorplanImage(
  file: File,
  targetCols = 80,
  threshold = 160
): Promise<ScenarioDefinition> {
  const bitmap = await createImageBitmap(file);
  // Copy the size now: an ImageBitmap reports 0x0 once close() has been called
  const { width, height } = bitmap;
  const aspect = height / width;
  const cols = Math.max(24, Math.min(120, targetCols));
  const rows = Math.max(20, Math.min(90, Math.round(cols * aspect)));

  const offscreen = document.createElement('canvas');
  offscreen.width = width;
  offscreen.height = height;
  const ctx = offscreen.getContext('2d');
  if (!ctx) {
    bitmap.close();
    throw new Error('Failed to acquire 2D canvas context for floorplan import.');
  }

  // Paint white backdrop first so transparent PNG regions are treated as walkable
  ctx.fillStyle = '#ffffff';
  ctx.fillRect(0, 0, width, height);
  ctx.drawImage(bitmap, 0, 0);
  const imgData = ctx.getImageData(0, 0, width, height);
  bitmap.close();

  const grid = GridMap.fromRGBA(
    imgData.data,
    width,
    height,
    cols,
    rows,
    threshold,
    0
  );

  const { start, goal } = findLargestComponentEndpoints(grid);

  return {
    id: 'custom_floorplan',
    name: `自定义平面图：${file.name}`,
    description:
      '已自动灰度二值化并下采样为栅格地图，起终点自动放置在最大连通可行区域两端；可拖动膨胀半径或手绘动态障测试重规划。',
    grid,
    start,
    goal,
    patrols: [],
    events: [],
  };
}

/**
 * Finds the largest 4-connected walkable region via BFS and places start/goal
 * near its top-left and bottom-right extremes so the imported map is immediately solvable.
 */
function findLargestComponentEndpoints(grid: GridMap): {
  start: number;
  goal: number;
} {
  const visited = new Uint8Array(grid.size);
  const queue = new Int32Array(grid.size);
  let bestComponent: number[] = [];

  for (let i = 0; i < grid.size; i++) {
    if (visited[i] || !grid.isWalkable(i)) continue;
    let head = 0;
    let tail = 0;
    queue[tail++] = i;
    visited[i] = 1;
    const comp: number[] = [];

    while (head < tail) {
      const cur = queue[head++];
      comp.push(cur);
      const x = grid.xOf(cur);
      const y = grid.yOf(cur);
      const dirs = [
        [x + 1, y],
        [x - 1, y],
        [x, y + 1],
        [x, y - 1],
      ];
      for (const [nx, ny] of dirs) {
        if (!grid.isWalkableXY(nx, ny)) continue;
        const nIdx = grid.index(nx, ny);
        if (!visited[nIdx]) {
          visited[nIdx] = 1;
          queue[tail++] = nIdx;
        }
      }
    }

    if (comp.length > bestComponent.length) {
      bestComponent = comp;
    }
  }

  if (bestComponent.length < 2) {
    return { start: 0, goal: grid.size - 1 };
  }

  let start = bestComponent[0];
  let goal = bestComponent[bestComponent.length - 1];
  let minSum = Infinity;
  let maxSum = -Infinity;

  for (const idx of bestComponent) {
    const sum = grid.xOf(idx) + grid.yOf(idx);
    if (sum < minSum) {
      minSum = sum;
      start = idx;
    }
    if (sum > maxSum) {
      maxSum = sum;
      goal = idx;
    }
  }

  return { start, goal };
}
