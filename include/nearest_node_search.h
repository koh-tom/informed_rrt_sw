#ifndef NEAREST_NODE_SEARCH_H
#define NEAREST_NODE_SEARCH_H

#include "node.h"

int nearest_node_search(Node nodes[], int num_nodes,
                        Node x_rand); // 最近傍ノードの探索
int find_near_nodes(Node nodes[], int num_nodes, Node x_new, double radius,
                    int *near_indices); // 近傍ノードの探索

#endif