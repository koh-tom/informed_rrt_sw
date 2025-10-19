#include "include/extend_node.h"

Node steer(Node x_nearest, Node x_rand, double step_size) {
  Node x_new;
  float dx = x_rand.coords[0] - x_nearest.coords[0];
  float dy = x_rand.coords[1] - x_nearest.coords[1];
  float distance = dx * dx + dy * dy;

  if (distance < step_size * step_size) {
    return x_rand; // 距離がステップサイズ以下ならx_randを返す
  }

  // 単位ベクトルを計算
  float ux = dx / distance;
  float uy = dy / distance;

  x_new.coords[0] = x_nearest.coords[0] + step_size * ux; // 新しいノードのx座標
  x_new.coords[1] = x_nearest.coords[1] + step_size * uy; // 新しいノードのy座標

  return x_new;
}