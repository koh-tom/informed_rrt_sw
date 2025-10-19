#ifndef REWIRE_H
#define REWIRE_H

#include "node.h"
#include "obstacle.h"

// 親ノードの選択
void choose_parent(Node *x_new, int nearest_idx, Node nodes[], int num_nodes,
                   int near_indices[], int num_near, Obstacle obstacles[],
                   int num_obstacles);

// 近傍ノードの再接続
void rewire(Node nodes[], int num_nodes, int new_node_idx, int near_indices[],
            int num_near, Obstacle obstacles[], int num_obstacles);

#endif
