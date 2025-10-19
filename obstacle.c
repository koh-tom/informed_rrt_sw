#include "include/obstacle.h"
#include "include/distance.h"
#include <math.h>
#include <stdlib.h>

// 外積計算
static float cross_product(Point2D a, Point2D b, Point2D c) {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// ソート比較関数
static int compare_points(const void *a, const void *b) {
  Point2D *p1 = (Point2D *)a;
  Point2D *p2 = (Point2D *)b;
  if (p1->x < p2->x)
    return -1;
  if (p1->x > p2->x)
    return 1;
  if (p1->y < p2->y)
    return -1;
  if (p1->y > p2->y)
    return 1;
  return 0;
}

// ランダムな凸多角形の障害物を生成
void generate_random_obstacles(Obstacle obstacles[], int num_obstacles,
                               float map_x_max, float map_y_max) {

  for (int i = 0; i < num_obstacles; i++) {
    // 1. ランダム点の生成
    int num_random_points = 8 + rand() % 8; // 8から15のランダムな点
    Point2D random_points[num_random_points];

    // 障害物のためのバウンディングボックスを定義
    float max_size = 3.0;
    float start_x = (float)(rand()) / RAND_MAX * (map_x_max - max_size);
    float start_y = (float)(rand()) / RAND_MAX * (map_y_max - max_size);

    for (int j = 0; j < num_random_points; j++) {
      random_points[j].x = start_x + (float)(rand()) / RAND_MAX * max_size;
      random_points[j].y = start_y + (float)(rand()) / RAND_MAX * max_size;
    }

    // 2. 点をx座標でソート
    qsort(random_points, num_random_points, sizeof(Point2D), compare_points);

    // 3. 凸包アルゴリズム
    Point2D hull[2 * num_random_points];
    int k = 0; // hullの頂点数

    // 下側の凸包を構築
    for (int j = 0; j < num_random_points; j++) {
      while (k >= 2 &&
             cross_product(hull[k - 2], hull[k - 1], random_points[j]) <= 0) {
        k--;
      }
      hull[k++] = random_points[j];
    }

    // 上側の凸包を構築
    // tは下側の凸包のサイズ
    for (int j = num_random_points - 2, t = k + 1; j >= 0; j--) {
      while (k >= t &&
             cross_product(hull[k - 2], hull[k - 1], random_points[j]) <= 0) {
        k--;
      }
      hull[k++] = random_points[j];
    }

    // 最後の点は最初の点と同じなので削除
    k--;

    // 4. 障害物に設定
    if (k >= 3 && k <= MAX_OBSTACLE_VERTICES) {
      obstacles[i].num_vertices = k;
      for (int v = 0; v < k; v++) {
        obstacles[i].vertices[v] = hull[v];
      }
    } else {
      // 頂点数が不適切な場合は三角形を生成
      obstacles[i].num_vertices = 3;
      obstacles[i].vertices[0] = (Point2D){start_x, start_y};
      obstacles[i].vertices[1] = (Point2D){start_x + max_size, start_y};
      obstacles[i].vertices[2] = (Point2D){start_x, start_y + max_size};
    }
  }
}