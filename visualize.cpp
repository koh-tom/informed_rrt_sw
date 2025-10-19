#include "include/visualize.h"
#include <opencv2/opencv.hpp>

#define IMG_WIDTH 600
#define IMG_HEIGHT 600
#define SCALE_FACTOR 60.0

void create_window(const char *window_name) { // ウィンドウの作成
  cv::namedWindow(window_name, cv::WINDOW_AUTOSIZE);
}

void destroy_window(const char *window_name) { // ウィンドウの破棄
  cv::destroyWindow(window_name);
}

void wait_key(int delay) { // キー入力待ち
  cv::waitKey(delay);
}

// RRTの可視化
void visualize_rrt(Node nodes[], int num_nodes, Node x_rand, int nearest_index,
                   Node x_new, Node goal_node, const Obstacle obstacles[],
                   int num_obstacles, const char *window_name) {
  cv::Mat img = cv::Mat::zeros(IMG_HEIGHT, IMG_WIDTH, CV_8UC3);
  img.setTo(cv::Scalar(255, 255, 255));

  for (int i = 0; i < num_obstacles; i++) {
    std::vector<cv::Point> obstacle_points;
    for (int j = 0; j < obstacles[i].num_vertices; j++) {
      obstacle_points.push_back(cv::Point(
          obstacles[i].vertices[j].x * SCALE_FACTOR,
          obstacles[i].vertices[j].y * SCALE_FACTOR));
    }
    if (!obstacle_points.empty()) {
      cv::fillConvexPoly(img, obstacle_points, cv::Scalar(200, 200, 200));
    }
  }

  cv::Point goal_pt(goal_node.coords[0] * SCALE_FACTOR,
                    goal_node.coords[1] * SCALE_FACTOR);     // ゴール地点
  cv::circle(img, goal_pt, 10, cv::Scalar(0, 255, 255), -1); // ゴールを描画

  for (int i = 0; i < num_nodes; ++i) {
    cv::Point p1(nodes[i].coords[0] * SCALE_FACTOR,
                 nodes[i].coords[1] * SCALE_FACTOR);
    if (nodes[i].parent != -1) {
      cv::Point p2(nodes[nodes[i].parent].coords[0] * SCALE_FACTOR,
                   nodes[nodes[i].parent].coords[1] * SCALE_FACTOR);
      cv::line(img, p1, p2, cv::Scalar(0, 0, 0), 1);
    }
    cv::circle(img, p1, 3, cv::Scalar(0, 0, 0), -1);
  }

  cv::Point x_rand_pt(x_rand.coords[0] * SCALE_FACTOR,
                      x_rand.coords[1] * SCALE_FACTOR);
  cv::circle(img, x_rand_pt, 5, cv::Scalar(0, 255, 0), -1);

  if (nearest_index != -1) {
    cv::Point nearest_pt(nodes[nearest_index].coords[0] * SCALE_FACTOR,
                         nodes[nearest_index].coords[1] * SCALE_FACTOR);
    cv::circle(img, nearest_pt, 5, cv::Scalar(255, 0, 0), -1);
  }

  cv::Point x_new_pt(x_new.coords[0] * SCALE_FACTOR,
                     x_new.coords[1] * SCALE_FACTOR);
  cv::circle(img, x_new_pt, 5, cv::Scalar(0, 0, 255), -1);
  if (nearest_index != -1) {
    cv::Point nearest_pt(nodes[nearest_index].coords[0] * SCALE_FACTOR,
                         nodes[nearest_index].coords[1] * SCALE_FACTOR);
    cv::line(img, nearest_pt, x_new_pt, cv::Scalar(255, 0, 0), 2);
  }

  cv::imshow(window_name, img);
  cv::waitKey(100);
}
