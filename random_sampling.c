#include "include/random_sampling.h"
#include "include/node.h"
#include <math.h>
#include <stdlib.h>

Node random_sample(double x_max, double y_max) {
  Node x_rand; //ランダム点
  x_rand.coords[0] = ((float)rand() / RAND_MAX) * x_max; //x座標の指定
  x_rand.coords[1] = ((float)rand() / RAND_MAX) * y_max; //y座標の指定
  return x_rand;
}