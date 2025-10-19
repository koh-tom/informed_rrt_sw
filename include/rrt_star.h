#ifndef RRT_STAR_H
#define RRT_STAR_H

#include "config.h"
#include "node.h"
#include "obstacle.h"
#include <stdbool.h>

typedef struct {
  int new_node_idx; // 追加された新しいノードのインデックス
  int nearest_node_idx;   // 最近傍ノードのインデックス
  Node x_rand;            // ランダムに生成されたノード
  bool goal_reached;      // ゴールに到達したかどうか
  bool max_nodes_reached; // 最大ノード数に達したかどうか
} RRTStarIterationResult;

typedef struct {
  Node *nodes;         // ノードの配列
  int num_nodes;       // 現在のノード数
  int max_nodes;       // 最大ノード数
  Node start_node;     // スタートノード
  Node goal_node;      // ゴールノード
  Obstacle *obstacles; // 障害物の配列
  int num_obstacles;   // 障害物の数
  float c_best;        // 現在の最良コスト
  int goal_node_idx; // ゴールノードのインデックス（未到達時は-1）
  double x_max;             // 最大x座標
  double y_max;             // 最大y座標
  double step_size;         // ステップサイズ
  double rrt_star_radius;   // RRT*の近傍探索半径
  double min_obstacle_dist; // 障害物間の最小距離
} RRTStar;

void rrt_star_init(RRTStar *rrt, const Config *config,
                   Obstacle obstacles[]);              // 初期化
RRTStarIterationResult rrt_star_iterate(RRTStar *rrt); // 1イテレーション実行
void rrt_star_free(RRTStar *rrt);                      // メモリ解放

#endif
