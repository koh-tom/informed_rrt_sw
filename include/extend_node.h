#ifndef EXTEND_NODE_H
#define EXTEND_NODE_H

#include "node.h"

// x_nearestからx_randに向かってSTEP_SIZEだけ進んだ新しいノードを生成する関数
Node steer(Node x_nearest, Node x_rand, double step_size);

#endif