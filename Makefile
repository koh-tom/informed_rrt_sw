# コンパイラ設定
CXX = g++
CC = gcc
# OpenCVのフラグを自動的に取得
OPENCV_CFLAGS = $(shell pkg-config --cflags opencv4)
OPENCV_LIBS = $(shell pkg-config --libs opencv4)

# -O2は最適化のため、-Wallはすべての警告を表示
CXXFLAGS = -std=c++11 -Wall -O2 -Iinclude $(OPENCV_CFLAGS)
CFLAGS = -std=c11 -Wall -O2 -Iinclude
# リンカーフラグ、-lmは数学ライブラリ用
LDFLAGS = -lm $(OPENCV_LIBS)

# ディレクトリとターゲット設定
SRC_DIR = .
OBJ_DIR = obj
OUT_DIR = output
TARGET = $(OUT_DIR)/informed_rrt_star

# C/C++ソースファイルをすべて取得
C_SRCS = $(wildcard $(SRC_DIR)/*.c)
CPP_SRCS = $(wildcard $(SRC_DIR)/*.cpp)

# オブジェクトファイルのリストを生成
C_OBJS = $(patsubst $(SRC_DIR)/%.c, $(OBJ_DIR)/%.o, $(C_SRCS))
CPP_OBJS = $(patsubst $(SRC_DIR)/%.cpp, $(OBJ_DIR)/%.o, $(CPP_SRCS))
OBJS = $(C_OBJS) $(CPP_OBJS)

# デフォルトターゲット
.PHONY: all
all: $(TARGET)

# 最終的な実行可能ファイルをリンクするルール
$(TARGET): $(OBJS) | $(OUT_DIR)
	$(CXX) $(OBJS) -o $(TARGET) $(LDFLAGS)
	@echo "Build complete. Executable is at $(TARGET)"

# Cソースファイルをオブジェクトファイルにコンパイルするルール
$(OBJ_DIR)/%.o: $(SRC_DIR)/%.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

# C++ソースファイルをオブジェクトファイルにコンパイルするルール
$(OBJ_DIR)/%.o: $(SRC_DIR)/%.cpp | $(OBJ_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

# ディレクトリを作成するルール
$(OBJ_DIR):
	mkdir -p $(OBJ_DIR)

$(OUT_DIR):
	mkdir -p $(OUT_DIR)

# ㇰリーンアップルール
.PHONY: clean
clean:
	rm -rf $(OBJ_DIR) $(OUT_DIR)
	@echo "Cleaned up build artifacts."
