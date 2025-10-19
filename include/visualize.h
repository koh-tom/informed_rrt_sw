#ifndef VISUALIZE_H
#define VISUALIZE_H

#include "node.h"
#include "obstacle.h"

#ifdef __cplusplus
extern "C" {
#endif

void create_window(const char* window_name);
void destroy_window(const char* window_name);
void wait_key(int delay);
void visualize_rrt(Node nodes[], int num_nodes, Node x_rand, int nearest_index, Node x_new, Node goal_node, const Obstacle obstacles[], int num_obstacles, const char* window_name);

#ifdef __cplusplus
}
#endif

#endif // VISUALIZE_H