#ifndef GEOM_H
#define GEOM_H

// 2D point
typedef struct {
  double x, y;
} Point2D;

// 2D line segment
typedef struct {
  Point2D p1, p2;
} Segment2D;

#endif // GEOM_H
