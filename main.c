#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "include/config.h"
#include "include/obstacle.h"
#include "include/rrt_star.h"
#include "include/visualize.h"

#define MAX_OBSTACLES 10 // 障害物の最大数

int main() {
  srand(time(NULL));

  // 設定の読み込み
  Config config = get_default_config();

  // 障害物のランダム生成
  Obstacle obstacles[MAX_OBSTACLES];
  generate_random_obstacles(obstacles, config.num_obstacles, config.x_max,
                            config.y_max);

  // RRTの初期化
  RRTStar rrt;
  rrt_star_init(&rrt, &config, obstacles);

  // ウィンドウの作成
  const char *window_name = "RRT* Visualization";
  create_window(window_name);

  // RRT*アルゴリズムの実行
  for (int i = 0; i < config.max_iterations; i++) {
    RRTStarIterationResult result = rrt_star_iterate(&rrt);

    // ビジュアライゼーションの更新
    Node x_new = (result.new_node_idx != -1) ? rrt.nodes[result.new_node_idx]
                                             : rrt.nodes[0];
    visualize_rrt(rrt.nodes, rrt.num_nodes, result.x_rand,
                  result.nearest_node_idx, x_new, rrt.goal_node, rrt.obstacles,
                  rrt.num_obstacles, window_name);

    if (result.max_nodes_reached) {
      break; // ノード数の上限に達した場合、終了
    }
  }

  // 6. 最終ビジュアライゼーションとクリーンアップ
  printf("終了。総ノード数: %d\n", rrt.num_nodes);
  visualize_rrt(rrt.nodes, rrt.num_nodes, rrt.start_node, -1, rrt.start_node,
                rrt.goal_node, rrt.obstacles, rrt.num_obstacles, window_name);
  wait_key(0);
  destroy_window(window_name);

  rrt_star_free(&rrt);

  return 0;
}