#include "include/config.h"

// デフォルト設定をConfig構造体に格納して返す
Config get_default_config() {
  Config config;
  config.x_max = 10.0;          // マップのx方向の最大値
  config.y_max = 10.0;          // マップのy方向の最大値
  config.max_iterations = 2000; // 最大イテレーション数
  config.max_nodes = 2000;      // 最大ノード数
  config.step_size = 0.5;       // ステップサイズ
  config.rrt_star_radius = 2.0; // RRT*の半径
  config.num_obstacles = 5;     // 障害物の数
  config.start_node = (Node){{1.0, 1.0}, -1, 0.0f}; // スタートノード
  config.goal_node = (Node){{9.0, 9.0}, -1, 0.0f};  // ゴールノード
  return config;
}
