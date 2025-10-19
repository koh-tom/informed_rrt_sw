#include "include/distance.h"
#include <float.h>
#include <math.h>

#define EPSILON 0.00000001

// 二点間の内積を計算
static double dot_product(Point2D v1, Point2D v2) {
  return v1.x * v2.x + v1.y * v2.y;
}

// 二点間の減算を行う
static Point2D vector_subtract(Point2D p1, Point2D p2) {
  Point2D result = {p1.x - p2.x, p1.y - p2.y};
  return result;
}

// ベクトルの長さの二乗を計算
static double vector_length_sq(Point2D v) { return dot_product(v, v); }

// 点pと線分sの最短距離を計算
double distance_point_to_segment(Point2D p, Segment2D s) {
  Point2D v = vector_subtract(s.p2, s.p1); // 線分のベクトル
  Point2D w = vector_subtract(p, s.p1); // 点から線分の始点へのベクトル

  double c1 =
      dot_product(w, v); // 点pから線分sの始点へのベクトルと線分のベクトルの内積

  if (c1 <= 0)
    return sqrt(vector_length_sq(vector_subtract(p, s.p1))); // 始点が最短距離

  double c2 = dot_product(v, v);
  if (c2 <= c1)
    return sqrt(vector_length_sq(vector_subtract(p, s.p2)));

  double b = c1 / c2;
  Point2D Pb = {s.p1.x + b * v.x, s.p1.y + b * v.y};
  return sqrt(vector_length_sq(vector_subtract(p, Pb)));
}

// 線分s1とs2の最短距離を計算
double distance_segment_to_segment(Segment2D s1, Segment2D s2) {
  Point2D u = vector_subtract(s1.p2, s1.p1);
  Point2D v = vector_subtract(s2.p2, s2.p1);
  Point2D w = vector_subtract(s1.p1, s2.p1);

  double a = dot_product(u, u);
  double b = dot_product(u, v);
  double c = dot_product(v, v);
  double d = dot_product(u, w);
  double e = dot_product(v, w);

  double D = a * c - b * b;
  double sc, tc;

  if (D < EPSILON) {
    sc = 0.0;
    tc = (b > c ? d / b : e / c);
  } else {
    sc = (b * e - c * d) / D;
    tc = (a * e - b * d) / D;
  }

  if (sc < 0.0)
    sc = 0.0;
  else if (sc > 1.0)
    sc = 1.0;
  if (tc < 0.0)
    tc = 0.0;
  else if (tc > 1.0)
    tc = 1.0;

  Point2D closest1 = {s1.p1.x + sc * u.x, s1.p1.y + sc * u.y};
  Point2D closest2 = {s2.p1.x + tc * v.x, s2.p1.y + tc * v.y};

  return sqrt(vector_length_sq(vector_subtract(closest1, closest2)));
}

// 点pと障害物群の最小距離を計算
double min_distance_to_obstacles(Point2D p, Obstacle obstacles[],
                                 int num_obstacles) {
  double min_dist = DBL_MAX;

  for (int i = 0; i < num_obstacles; i++) {
    for (int j = 0; j < obstacles[i].num_vertices; j++) {
      Point2D p1 = {obstacles[i].vertices[j].x, obstacles[i].vertices[j].y};
      Point2D p2 = {
          obstacles[i].vertices[(j + 1) % obstacles[i].num_vertices].x,
          obstacles[i].vertices[(j + 1) % obstacles[i].num_vertices].y};
      Segment2D s = {p1, p2};
      double dist = distance_point_to_segment(p, s);
      if (dist < min_dist) {
        min_dist = dist;
      }
    }
  }

  return min_dist;
}

// 障害物間の最小距離を計算
double min_distance_between_obstacles(Obstacle obstacles[], int num_obstacles) {
  double min_dist = DBL_MAX;

  for (int i = 0; i < num_obstacles; i++) {
    for (int j = i + 1; j < num_obstacles; j++) {
      for (int k = 0; k < obstacles[i].num_vertices; k++) {
        for (int l = 0; l < obstacles[j].num_vertices; l++) {
          Point2D p1 = {obstacles[i].vertices[k].x, obstacles[i].vertices[k].y};
          Point2D p2 = {
              obstacles[i].vertices[(k + 1) % obstacles[i].num_vertices].x,
              obstacles[i].vertices[(k + 1) % obstacles[i].num_vertices].y};
          Segment2D s1 = {p1, p2};

          Point2D p3 = {obstacles[j].vertices[l].x, obstacles[j].vertices[l].y};
          Point2D p4 = {
              obstacles[j].vertices[(l + 1) % obstacles[j].num_vertices].x,
              obstacles[j].vertices[(l + 1) % obstacles[j].num_vertices].y};
          Segment2D s2 = {p3, p4};

          double dist = distance_segment_to_segment(s1, s2);
          if (dist < min_dist) {
            min_dist = dist;
          }
        }
      }
    }
  }

  return min_dist;
}

// ノード間のユークリッド距離を計算
double node_distance(Node n1, Node n2) {
  double dx = n1.coords[0] - n2.coords[0];
  double dy = n1.coords[1] - n2.coords[1];
  return sqrt(dx * dx + dy * dy);
}