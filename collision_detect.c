#include "include/collision_detect.h"
#include "include/distance.h"

static float cross(Point2D p1, Point2D p2, Point2D p3) {
  return (p2.x - p1.x) * (p3.y - p1.y) - (p2.y - p1.y) * (p3.x - p1.x);
}

static bool lines_intersect(Point2D p1, Point2D p2, Point2D q1, Point2D q2) {
  float d1 = cross(q1, q2, p1);
  float d2 = cross(q1, q2, p2);

  float d3 = cross(p1, p2, q1);
  float d4 = cross(p1, p2, q2);

  if ((d1 * d2 < 0.0f) && (d3 * d4 < 0.0f)) {
    return true; // 交差している場合
  }
  return false; // 交差していない場合
}

bool is_path_in_collision(Point2D start_node, Point2D end_node,
                          Point2D polygon[], int num) {
  for (int i = 0; i < num; i++) {
    Point2D p1 = polygon[i];
    Point2D p2 = polygon[(i + 1) % num];

    if (lines_intersect(start_node, end_node, p1, p2)) {
      return true;
    }
  }
  return false;
}
