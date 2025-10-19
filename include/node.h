#ifndef NODE_H
#define NODE_H

#define DIMENSIONS 2 // 2次元

typedef struct {
  float coords[DIMENSIONS]; // 各ノードの座標(0->x, 1->y)
  int parent;               // 親ノードのインデックス
  float cost;               // スタートノードからのコスト
} Node;

#endif