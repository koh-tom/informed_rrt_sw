#ifndef INFORMED_SAMPLING_H
#define INFORMED_SAMPLING_H

#include "node.h"

// informed RRT*のサンプリング関数
Node informed_sample(Node start_node, Node goal_node, float c_best,
                     double x_max, double y_max);

#endif
