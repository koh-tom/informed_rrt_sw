#ifndef COLLISION_DETECT_H
#define COLLISION_DETECT_H

#include "distance.h"
#include <stdbool.h>

bool is_path_in_collision(Point2D start_node, Point2D end_node,
                          Point2D polygon[], int num_vertices);

#endif
