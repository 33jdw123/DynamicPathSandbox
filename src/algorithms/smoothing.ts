import type { GridMap } from '../core/grid';

/**
 * Supercover Bresenham Line-of-Sight check that strictly respects
 * no-corner-cutting: whenever the ray steps diagonally from (x, y) to
 * (x + sx, y + sy), both orthogonal flank cells must also be walkable.
 */
export function hasLineOfSight(grid: GridMap, fromIdx: number, toIdx: number): boolean {
  if (!grid.isWalkable(fromIdx) || !grid.isWalkable(toIdx)) return false;
  if (fromIdx === toIdx) return true;

  let x0 = grid.xOf(fromIdx);
  let y0 = grid.yOf(fromIdx);
  const x1 = grid.xOf(toIdx);
  const y1 = grid.yOf(toIdx);

  const dx = Math.abs(x1 - x0);
  const dy = Math.abs(y1 - y0);
  const sx = x0 < x1 ? 1 : -1;
  const sy = y0 < y1 ? 1 : -1;

  let err = dx - dy;

  while (x0 !== x1 || y0 !== y1) {
    const e2 = 2 * err;
    const stepX = e2 > -dy;
    const stepY = e2 < dx;

    if (stepX && stepY) {
      // Diagonal step: both flanking orthogonal cells must be walkable
      if (!grid.isWalkableXY(x0 + sx, y0) || !grid.isWalkableXY(x0, y0 + sy)) {
        return false;
      }
      err -= dy;
      err += dx;
      x0 += sx;
      y0 += sy;
    } else if (stepX) {
      err -= dy;
      x0 += sx;
    } else if (stepY) {
      err += dx;
      y0 += sy;
    }

    if (!grid.isWalkableXY(x0, y0)) {
      return false;
    }
  }

  return true;
}

/**
 * Greedy string-pulling path smoother using supercover Line-of-Sight.
 * Reduces jagged 8-connected grid polylines into taut collision-free waypoints.
 */
export function smoothPath(grid: GridMap, path: ReadonlyArray<number>): number[] {
  if (path.length <= 2) return path.slice();

  const smoothed: number[] = [path[0]];
  let anchor = 0;

  while (anchor < path.length - 1) {
    let farthest = anchor + 1;
    // Scan forward for the farthest waypoint still visible from anchor
    for (let i = anchor + 2; i < path.length; i++) {
      if (hasLineOfSight(grid, path[anchor], path[i])) {
        farthest = i;
      } else {
        break;
      }
    }
    smoothed.push(path[farthest]);
    anchor = farthest;
  }

  return smoothed;
}

/**
 * Computes exact Euclidean polyline length for a smoothed waypoint list.
 */
export function computeEuclideanPathLength(
  grid: GridMap,
  path: ReadonlyArray<number>
): number {
  if (path.length === 0) return Infinity;
  let total = 0;
  for (let i = 1; i < path.length; i++) {
    const dx = grid.xOf(path[i]) - grid.xOf(path[i - 1]);
    const dy = grid.yOf(path[i]) - grid.yOf(path[i - 1]);
    total += Math.hypot(dx, dy);
  }
  return total;
}
