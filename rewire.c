#include "include/rewire.h"
#include "include/collision_detect.h"
#include "include/distance.h"
#include "include/node.h"
#include "include/obstacle.h"
#include <float.h>
#include <math.h>
#include <stdio.h>

// 新しいノードx_newの親を、近傍ノードの中からコストが最小になるように選択する
void choose_parent(Node *x_new, int nearest_idx, Node nodes[], int num_nodes,
                   int near_indices[], int num_near, Obstacle obstacles[],
                   int num_obstacles) {
  int min_idx = nearest_idx; // 最小コストのノードインデックス
  float min_cost =
      nodes[nearest_idx].cost +
      node_distance(nodes[nearest_idx], *x_new); // 最近傍ノードのコスト

  for (int i = 0; i < num_near; i++) { // 近傍ノードを順に確認
    int current_idx = near_indices[i];
    Node near_node = nodes[current_idx];

    Point2D start_pt = {near_node.coords[0], near_node.coords[1]}; // 近傍ノード
    Point2D end_pt = {x_new->coords[0], x_new->coords[1]}; // x_newノード

    bool collision = false;
    for (int j = 0; j < num_obstacles; j++) { // 障害物との衝突確認
      if (is_path_in_collision(start_pt, end_pt, obstacles[j].vertices,
                               obstacles[j].num_vertices)) {
        collision = true;
        break;
      }
    }

    if (!collision) { // 衝突しない場合、コストを計算
      float current_cost = near_node.cost + node_distance(near_node, *x_new);
      if (current_cost < min_cost) {
        min_cost = current_cost;
        min_idx = current_idx;
      }
    }
  }
  x_new->parent = min_idx; // 最小コストのノードを親に設定
  x_new->cost = min_cost;  // コストを更新
}

// x_newの近傍ノードの親をx_newに変更することでコストが削減できるか確認し、可能であれば再接続する
void rewire(Node nodes[], int num_nodes, int new_node_idx, int near_indices[],
            int num_near, Obstacle obstacles[], int num_obstacles) {
  Node new_node = nodes[new_node_idx]; // 新しいノード

  for (int i = 0; i < num_near; i++) {   // 近傍ノードを順に確認
    int current_idx = near_indices[i];   // 近傍ノードのインデックス
    Node near_node = nodes[current_idx]; // 近傍ノード

    float cost_via_new_node =
        new_node.cost + node_distance(new_node, near_node); // x_new経由のコスト

    if (cost_via_new_node < near_node.cost) { // コスト削減可能なら再接続を検討
      Point2D start_pt = {new_node.coords[0], new_node.coords[1]};
      Point2D end_pt = {near_node.coords[0], near_node.coords[1]};

      bool collision = false;
      for (int j = 0; j < num_obstacles; j++) { // 障害物との衝突確認
        if (is_path_in_collision(start_pt, end_pt, obstacles[j].vertices,
                                 obstacles[j].num_vertices)) {
          collision = true;
          break;
        }
      }

      if (!collision) { // 衝突しない場合、再接続を実行
        printf("再接続 ノード %d -> ノード %d, コスト: %.2f -> %.2f\n",
               current_idx, new_node_idx, cost_via_new_node, near_node.cost);
        nodes[current_idx].parent = new_node_idx;
        nodes[current_idx].cost = cost_via_new_node;
      }
    }
  }
}
