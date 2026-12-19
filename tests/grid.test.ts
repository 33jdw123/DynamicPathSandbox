import { describe, expect, it } from 'vitest';
import { CELL_EMPTY, CELL_STATIC, GridMap } from '../src/core/grid';
import { SQRT2 } from '../src/core/heuristics';
import { hasLineOfSight, smoothPath } from '../src/algorithms/smoothing';

describe('GridMap & C-Space & Smoothing', () => {
  it('strictly prevents diagonal corner-cutting', () => {
    const grid = new GridMap(5, 5);
    // Block (2, 1): diagonal (1, 1) -> (2, 2) must be blocked!
    grid.setCell(grid.index(2, 1), CELL_STATIC);

    expect(grid.edgeCost(grid.index(1, 1), grid.index(2, 2))).toBe(Infinity);
    expect(grid.edgeCost(grid.index(2, 2), grid.index(1, 1))).toBe(Infinity);

    // Clear (2, 1): diagonal is now legal with cost SQRT2
    grid.setCell(grid.index(2, 1), CELL_EMPTY);
    expect(grid.edgeCost(grid.index(1, 1), grid.index(2, 2))).toBeCloseTo(SQRT2, 12);
  });

  it('computes multi-source BFS C-Space inflation accurately and reports flipped cells', () => {
    const grid = new GridMap(9, 9, 0);
    const center = grid.index(4, 4);
    grid.setCell(center, CELL_STATIC);
    expect(grid.isWalkable(grid.index(3, 3))).toBe(true);

    const flipped = grid.setInflationRadius(1);
    // 8 surrounding cells become blocked
    expect(flipped.length).toBe(8);
    expect(grid.isWalkable(grid.index(3, 3))).toBe(false);
    expect(grid.isInflatedOnly(grid.index(3, 3))).toBe(true);
    expect(grid.isWalkable(grid.index(2, 2))).toBe(true);

    const restored = grid.setInflationRadius(0);
    expect(restored.length).toBe(8);
    expect(grid.isWalkable(grid.index(3, 3))).toBe(true);
  });

  it('converts RGBA image buffers into binary occupancy grids', () => {
    // 4x4 image where left half is black (wall) and right half is white (free)
    const rgba = new Uint8ClampedArray(4 * 4 * 4);
    for (let y = 0; y < 4; y++) {
      for (let x = 0; x < 4; x++) {
        const off = (y * 4 + x) * 4;
        const val = x < 2 ? 20 : 250;
        rgba[off] = val;
        rgba[off + 1] = val;
        rgba[off + 2] = val;
        rgba[off + 3] = 255;
      }
    }

    const grid = GridMap.fromRGBA(rgba, 4, 4, 4, 4, 128);
    expect(grid.isWalkableXY(0, 0)).toBe(false);
    expect(grid.isWalkableXY(1, 3)).toBe(false);
    expect(grid.isWalkableXY(2, 0)).toBe(true);
    expect(grid.isWalkableXY(3, 3)).toBe(true);
  });

  it('supercover line-of-sight never cuts corners when smoothing', () => {
    const grid = new GridMap(6, 6);
    grid.setCell(grid.index(2, 1), CELL_STATIC);
    grid.setCell(grid.index(1, 2), CELL_STATIC);

    // Ray from (0,0) to (3,3) passes right through the pinched corner (2,1)-(1,2)
    expect(hasLineOfSight(grid, grid.index(0, 0), grid.index(3, 3))).toBe(false);

    // Clear obstacle: now clear line of sight
    grid.setCell(grid.index(2, 1), CELL_EMPTY);
    grid.setCell(grid.index(1, 2), CELL_EMPTY);
    expect(hasLineOfSight(grid, grid.index(0, 0), grid.index(3, 3))).toBe(true);

    const rawPath = [
      grid.index(0, 0),
      grid.index(1, 0),
      grid.index(2, 1),
      grid.index(3, 2),
      grid.index(3, 3),
    ];
    const smoothed = smoothPath(grid, rawPath);
    expect(smoothed).toEqual([grid.index(0, 0), grid.index(3, 3)]);
  });
});
