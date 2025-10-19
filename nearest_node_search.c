#include "include/nearest_node_search.h"
#include <float.h>

// nodes配列からx_randに最も近いノードのインデックスを返す
int nearest_node_search(Node nodes[], int num_nodes, Node x_rand) {
  int nearest_index = -1;       // 最近傍ノードのインデックス
  float min_distance = FLT_MAX; // 最小距離の初期化

  for (int i = 0; i < num_nodes; i++) {
    float dx = nodes[i].coords[0] - x_rand.coords[0]; // x方向の距離
    float dy = nodes[i].coords[1] - x_rand.coords[1]; // y方向の距離
    float distance = dx * dx + dy * dy; // ユークリッド距離の二乗を計算

    if (distance < min_distance) {
      min_distance = distance; // 最小距離を更新
      nearest_index = i; // 最近傍ノードのインデックスを更新
    }
  }
  return nearest_index;
}

// x_newの近傍にあるノードを探し、そのインデックスをnear_indicesに格納する
int find_near_nodes(Node nodes[], int num_nodes, Node x_new, double radius,
                    int *near_indices) {
  int numbers_near = 0; // 近傍ノードの数

  for (int i = 0; i < num_nodes; i++) {
    float dx = nodes[i].coords[0] - x_new.coords[0]; // x方向の距離
    float dy = nodes[i].coords[1] - x_new.coords[1]; // y方向の距離
    float distance = dx * dx + dy * dy; // ユークリッド距離の二乗を計算
    if (distance <= (radius * radius)) {
      near_indices[numbers_near] = i;
      numbers_near++;
    }
  }
  return numbers_near;
}