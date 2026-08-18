#!/usr/bin/env bash
set -euo pipefail

readonly SCAN_PLANNER_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
readonly DOG3_DOCKER_IMAGE="scan-planner-dog3:humble-arm64"
readonly DOG3_DOCKERFILE="$SCAN_PLANNER_DIR/deploy/dog3/Dockerfile"
readonly VENDOR_DIR="$SCAN_PLANNER_DIR/src/dog3_vendor"

if [[ ! -f /app/opt/ros/humble/setup.bash ]]; then
  echo "错误：本脚本只用于 dog3；未找到 /app/opt/ros/humble/setup.bash。" >&2
  exit 2
fi

if ! command -v docker >/dev/null 2>&1; then
  echo "错误：dog3 上未找到 docker 命令。" >&2
  exit 2
fi

for package_file in \
  "$VENDOR_DIR/pcl_msgs/package.xml" \
  "$VENDOR_DIR/perception_pcl/pcl_conversions/package.xml" \
  "$VENDOR_DIR/vision_opencv/cv_bridge/package.xml"; do
  if [[ ! -f "$package_file" ]]; then
    echo "错误：缺少 dog3 构建依赖源码：$package_file" >&2
    echo "请从部署电脑重新同步完整的 5b 目录。" >&2
    exit 2
  fi
done

echo "构建 dog3 ARM64 编译/运行镜像：$DOG3_DOCKER_IMAGE"
docker build \
  --network host \
  --tag "$DOG3_DOCKER_IMAGE" \
  --file "$DOG3_DOCKERFILE" \
  "$SCAN_PLANNER_DIR/deploy/dog3"

echo "在 dog3 ARM64 容器中编译5b（Release，最多2个并行任务）"
docker run --rm \
  --network host \
  --ipc host \
  -e SCAN_PLANNER_IN_DOCKER=1 \
  -e RMW_IMPLEMENTATION=rmw_zenoh_cpp \
  -v /app:/app:ro \
  -v /userdata/1_heng:/userdata/1_heng \
  -w "$SCAN_PLANNER_DIR" \
  "$DOG3_DOCKER_IMAGE" \
  bash -lc '
    set -euo pipefail
    set +u
    source /app/opt/ros/humble/setup.bash
    source /app/idl_msgs/local_setup.bash
    set -u
    colcon build \
      --merge-install \
      --parallel-workers 2 \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  '

echo "dog3 编译完成。"
echo "运行环境检查：bash $SCAN_PLANNER_DIR/1_run_scanplanner.sh --check"
echo "启动规划器：bash $SCAN_PLANNER_DIR/1_run_scanplanner.sh"
