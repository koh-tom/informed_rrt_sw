#ifndef OBSTACLE_H
#define OBSTACLE_H

#include "geom.h"

#define MAX_OBSTACLE_VERTICES 10 // 障害物の頂点の最大数

// 多角形障害物を表す構造体
typedef struct {
  Point2D vertices[MAX_OBSTACLE_VERTICES]; // 頂点の配列
  int num_vertices;                        // 頂点の数
} Obstacle;

// ランダムな凸多角形の障害物を生成
void generate_random_obstacles(Obstacle obstacles[], int num_obstacles,
                               float map_x_max, float map_y_max);

#endif
