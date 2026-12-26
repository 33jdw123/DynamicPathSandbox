/**
 * 8-connected Bresenham line from (x0, y0) to (x1, y1), both ends included.
 * Used to fill the gaps between two pointer events while drawing.
 */
export function lineCells(
  x0: number,
  y0: number,
  x1: number,
  y1: number
): Array<[number, number]> {
  const dx = Math.abs(x1 - x0);
  const dy = Math.abs(y1 - y0);
  const sx = x0 < x1 ? 1 : -1;
  const sy = y0 < y1 ? 1 : -1;
  let err = dx - dy;
  const out: Array<[number, number]> = [[x0, y0]];

  while (x0 !== x1 || y0 !== y1) {
    const e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x0 += sx;
    }
    if (e2 < dx) {
      err += dx;
      y0 += sy;
    }
    out.push([x0, y0]);
  }
  return out;
}
