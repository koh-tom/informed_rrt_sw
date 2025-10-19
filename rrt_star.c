#include "include/rrt_star.h"
#include "include/collision_detect.h"
#include "include/config.h"
#include "include/distance.h"
#include "include/extend_node.h"
#include "include/nearest_node_search.h"
#include "include/rewire.h"
#include <float.h>
#include <stdio.h>
#include <stdlib.h>

// informed RRT*とrandom RRT*の切り替え
#define INFORMED_RRT_STAR

#ifdef INFORMED_RRT_STAR
#include "include/informed_sampling.h"
#else
#include "include/random_sampling.h"
#endif

// RRT*アルゴリズムの初期化
void rrt_star_init(RRTStar *rrt, const Config *config, Obstacle obstacles[]) {
  rrt->num_nodes = 0;                             // 初期ノード数
  rrt->max_nodes = config->max_nodes;             // 最大ノード数
  rrt->start_node = config->start_node;           // スタートノード
  rrt->goal_node = config->goal_node;             // ゴールノード
  rrt->obstacles = obstacles;                     // 障害物の配列
  rrt->num_obstacles = config->num_obstacles;     // 障害物の数
  rrt->x_max = config->x_max;                     // 最大x座標
  rrt->y_max = config->y_max;                     // 最大y座標
  rrt->step_size = config->step_size;             // ステップサイズ
  rrt->rrt_star_radius = config->rrt_star_radius; // RRT*の近傍探索半径
  rrt->c_best = FLT_MAX; // 現在の最良コスト（初期値は無限大）
  rrt->goal_node_idx = -1; // ゴールノードのインデックス（未到達時は-1）

  rrt->nodes =
      (Node *)malloc(sizeof(Node) * rrt->max_nodes); // ノード配列のメモリ確保

  if (rrt->nodes == NULL) {
    fprintf(stderr, "ノードのメモリ確保に失敗。\n");
    exit(EXIT_FAILURE);
  }

  rrt->nodes[0] = rrt->start_node;
  rrt->nodes[0].parent = -1;
  rrt->nodes[0].cost = 0.0f;
  rrt->num_nodes = 1;

  rrt->min_obstacle_dist =
      min_distance_between_obstacles(rrt->obstacles, rrt->num_obstacles);
  if (rrt->min_obstacle_dist == 0) { // 障害物が接触している場合の対策
    printf("Warning: "
           "障害物間の最小距離が0です。min_obstacle_distを1.0に設定します。\n");
    rrt->min_obstacle_dist = 1.0;
  }
}

RRTStarIterationResult rrt_star_iterate(RRTStar *rrt) { // 1イテレーション実行

  RRTStarIterationResult result = {-1, -1, {0}, false, false}; // 初期化

#ifdef INFORMED_RRT_STAR // informed RRT*のサンプリング

  Node x_rand =
      informed_sample(rrt->start_node, rrt->goal_node, rrt->c_best, rrt->x_max,
                      rrt->y_max); // ランダムノードの生成

#else

  Node x_rand = random_sample(rrt->x_max, rrt->y_max);

#endif

  result.x_rand = x_rand; // ランダムノードを結果に保存

  int nearest_index = nearest_node_search(rrt->nodes, rrt->num_nodes,
                                          x_rand); // 最近傍ノードの探索

  result.nearest_node_idx =
      nearest_index; // 最近傍ノードのインデックスを結果に保存

  Point2D nearest_point = {
      rrt->nodes[nearest_index].coords[0], // 最近傍ノードのx座標
      rrt->nodes[nearest_index].coords[1]  // 最近傍ノードのy座標
  };

  double dist_to_obs =
      min_distance_to_obstacles(nearest_point, rrt->obstacles,
                                rrt->num_obstacles); // 障害物までの最小距離

  double current_step_size = rrt->step_size; // 現在のステップサイズ

  if (dist_to_obs <
      rrt->min_obstacle_dist) { // 障害物に近い場合、ステップサイズを調整
    current_step_size = rrt->min_obstacle_dist / 2.0;
  }

  // 新ノードの生成
  Node x_new = steer(rrt->nodes[nearest_index], x_rand, current_step_size);

  // 近傍ノードのインデックス配列のメモリ確保
  int *near_indices = (int *)malloc(sizeof(int) * rrt->num_nodes);

  if (near_indices == NULL) {
    fprintf(stderr, "近傍ノードのメモリ確保に失敗。\n");
    return result;
  }

  // 近傍ノードの探索
  int numbers_near = find_near_nodes(rrt->nodes, rrt->num_nodes, x_new,
                                     rrt->rrt_star_radius, near_indices);

  // 親ノードの選択
  choose_parent(&x_new, nearest_index, rrt->nodes, rrt->num_nodes, near_indices,
                numbers_near, rrt->obstacles, rrt->num_obstacles);

  Point2D start_node_pt = {rrt->nodes[x_new.parent].coords[0],
                           rrt->nodes[x_new.parent].coords[1]}; // 親ノード

  Point2D end_node_pt = {x_new.coords[0], x_new.coords[1]}; // x_newノード

  bool collision = false;

  for (int j = 0; j < rrt->num_obstacles; j++) {

    if (is_path_in_collision(start_node_pt, end_node_pt,
                             rrt->obstacles[j].vertices,
                             rrt->obstacles[j].num_vertices)) {

      collision = true;

      break;
    }
  }

  if (!collision) {

    int new_node_idx = rrt->num_nodes; // 新ノードのインデックス

    rrt->nodes[new_node_idx] = x_new; // ノード配列に新ノードを追加

    rrt->num_nodes++; // ノード数を更新

    result.new_node_idx = new_node_idx; // 新ノードのインデックスを結果に保存

    // 近傍ノードの再接続
    rewire(rrt->nodes, rrt->num_nodes, new_node_idx, near_indices, numbers_near,
           rrt->obstacles, rrt->num_obstacles);

    float dx = x_new.coords[0] - rrt->goal_node.coords[0]; // ゴールとのx距離

    float dy = x_new.coords[1] - rrt->goal_node.coords[1]; // ゴールとのy距離

    if (dx * dx + dy * dy < rrt->step_size * rrt->step_size) { // ゴール到達確認

      Point2D new_node_point = {x_new.coords[0], x_new.coords[1]};

      Point2D goal_point = {rrt->goal_node.coords[0], rrt->goal_node.coords[1]};

      bool goal_collision = false; // ゴールへの衝突確認

      for (int j = 0; j < rrt->num_obstacles; j++) { // 障害物との衝突確認

        if (is_path_in_collision(new_node_point, goal_point,
                                 rrt->obstacles[j].vertices,
                                 rrt->obstacles[j].num_vertices)) {

          goal_collision = true;

          break;
        }
      }

      if (!goal_collision) { // 衝突しない場合、ゴールに到達

        float cost_to_goal = x_new.cost + node_distance(x_new, rrt->goal_node);

        if (cost_to_goal < rrt->c_best) { // 最良コストの更新

          rrt->c_best = cost_to_goal; // 最良コストを更新

          printf("ゴールに到達。総コスト： %f\n", rrt->c_best);

          // ゴールノードを追加または更新
          if (rrt->goal_node_idx != -1) {
            // 既にゴールノードが存在する場合、更新
            rrt->nodes[rrt->goal_node_idx].parent = new_node_idx;

            // コストも更新
            rrt->nodes[rrt->goal_node_idx].cost = rrt->c_best;

          } else {
            // ゴールノードが存在しない場合、追加
            rrt->goal_node_idx = rrt->num_nodes;

            // ゴールノードをノード配列に追加
            rrt->nodes[rrt->goal_node_idx] = rrt->goal_node;

            // ゴールノードの親を新ノードに設定
            rrt->nodes[rrt->goal_node_idx].parent = new_node_idx;

            // ゴールノードのコストを更新
            rrt->nodes[rrt->goal_node_idx].cost = rrt->c_best;

            rrt->num_nodes++;
          }
          result.goal_reached = true; // ゴール到達フラグを設定
        }
      }
    }
  }

  if (rrt->num_nodes >= rrt->max_nodes) { // 最大ノード数に達した場合

    printf("最大ノード数に達しました。\n");

    result.max_nodes_reached = true;
  }

  free(near_indices); // 近傍ノード配列のメモリ解放

  return result; // 結果を返す
}

void rrt_star_free(RRTStar *rrt) {
  if (rrt->nodes != NULL) {
    free(rrt->nodes);
    rrt->nodes = NULL;
  }
}
