import { AStarPlanner } from './astar';

/**
 * Uninformed shortest-path Dijkstra planner.
 * Used as both the visualization baseline and exact optimality oracle in tests.
 */
export class DijkstraPlanner extends AStarPlanner {
  constructor() {
    super('dijkstra');
  }
}
