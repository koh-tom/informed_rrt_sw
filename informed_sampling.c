#include "include/informed_sampling.h"
#include "include/distance.h"
#include "include/random_sampling.h"
#include <float.h>
#include <stdlib.h>

Node informed_sample(Node start_node, Node goal_node, float c_best,
                     double x_max, double y_max) {
  // c_bestが無限大の場合(初回ゴールに到達するまで)、ランダムサンプリングを行う
  if (c_best == FLT_MAX) {
    return random_sample(x_max, y_max);
  }

  // 楕円内にランダムサンプリングを行う
  while (1) {
    Node sample = random_sample(x_max, y_max);
    if (node_distance(start_node, sample) + node_distance(sample, goal_node) <=
        c_best) {
      return sample;
    }
  }
}
