#ifndef CONFIG_H
#define CONFIG_H

#include "node.h"

// RRTアルゴリズムの設定を保持する構造体
typedef struct {
  double x_max;           // マップのx方向の最大値
  double y_max;           // マップのy方向の最大値
  int max_iterations;     // 最大イテレーション数
  int max_nodes;          // 最大ノード数
  double step_size;       // ステップサイズ
  double rrt_star_radius; // RRT*の半径
  int num_obstacles;      // 障害物の数
  Node start_node;        // 開始ノード
  Node goal_node;         // 目標ノード
} Config;

// デフォルト設定を読み込む関数
Config get_default_config();

#endif