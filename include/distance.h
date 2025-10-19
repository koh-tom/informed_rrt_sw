#ifndef DISTANCE_H
#define DISTANCE_H

#include "geom.h"
#include "node.h"
#include "obstacle.h"

double distance_point_to_segment(Point2D p, Segment2D s); // 点と線分の距離
double distance_segment_to_segment(Segment2D s1,
                                   Segment2D s2); // 線分と線分の距離
double min_distance_to_obstacles(Point2D p, Obstacle obstacles[],
                                 int num_obstacles); // 点と障害物群の最小距離
double min_distance_between_obstacles(Obstacle obstacles[],
                                      int num_obstacles); // 障害物間の最小距離
double node_distance(Node n1, Node n2); // ノード間の距離

#endif
