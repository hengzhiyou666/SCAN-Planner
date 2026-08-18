#!/usr/bin/env bash
set -eo pipefail

readonly SCAN_PLANNER_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
readonly RUNTIME_SETUP="$SCAN_PLANNER_DIR/../0_source_env/setup_base_env.sh"
readonly MODULE_NAME="5b_scanplanner_o_local_path"
readonly LAUNCH_FILE="mode3_i_global_o_localpath.launch.py"
readonly DOG3_DOCKER_IMAGE="scan-planner-dog3:humble-arm64"

usage() {
  cat <<'EOF'
用法：
  ./1_run_scanplanner.sh
  ./1_run_scanplanner.sh --check
  ./1_run_scanplanner.sh --help

说明：
  本脚本始终启动 scan_planner_node。
  PC上是否同时启动RViz由 planner_params.yaml 中的
  visualization.use_rviz 控制；dog3环境强制不启动RViz。
  模式、话题、坐标系和算法参数全部由 planner_params.yaml 提供，
  不接受命令行参数覆盖。
EOF
}

case "${1:-}" in
  "")
    CHECK_ONLY=0
    ;;
  --check)
    CHECK_ONLY=1
    ;;
  -h|--help)
    usage
    exit 0
    ;;
  *)
    echo "错误：不支持启动参数 '$1'；请只修改 planner_params.yaml。" >&2
    usage >&2
    exit 2
    ;;
esac

if (($# > 1)); then
  echo "错误：本脚本不接受额外启动参数；请只修改 planner_params.yaml。" >&2
  exit 2
fi

# dog3 的系统根分区较小，PCL/OpenCV 等运行库统一放在 Docker 镜像中。
# 在 dog3 主机执行本脚本时自动进入容器；容器内再次执行时由此变量防止递归。
if [[ "${SCAN_PLANNER_IN_DOCKER:-0}" != 1 \
  && -f /app/opt/ros/humble/setup.bash \
  && -S /var/run/docker.sock ]]; then
  if ! command -v docker >/dev/null 2>&1; then
    echo "错误：检测到 dog3 环境，但未找到 docker 命令。" >&2
    exit 2
  fi
  if ! docker image inspect "$DOG3_DOCKER_IMAGE" >/dev/null 2>&1; then
    echo "错误：尚未构建 dog3 运行镜像：$DOG3_DOCKER_IMAGE" >&2
    echo "请先执行：bash $SCAN_PLANNER_DIR/2_build_dog3.sh" >&2
    exit 2
  fi

  # /app_param 包含当前 dog3 专属的 Zenoh namespace；缺少它会看不到机器狗话题。
  exec docker run --rm \
    --network host \
    --ipc host \
    --cap-add SYS_NICE \
    --ulimit memlock=-1:-1 \
    --ulimit rtprio=99:99 \
    --init \
    -e SCAN_PLANNER_IN_DOCKER=1 \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_zenoh_cpp}" \
    -v /app:/app:ro \
    -v /app_param:/app_param:ro \
    -v /userdata/1_heng:/userdata/1_heng \
    -v /etc/localtime:/etc/localtime:ro \
    -w "$SCAN_PLANNER_DIR" \
    "$DOG3_DOCKER_IMAGE" \
    bash "$SCAN_PLANNER_DIR/1_run_scanplanner.sh" "$@"
fi

if [[ ! -f "$RUNTIME_SETUP" ]]; then
  echo "错误：未找到公共环境脚本：$RUNTIME_SETUP" >&2
  exit 2
fi

# 普通 ros2 bag play 和 dog3 厂家节点都默认使用 Domain 0。5b 未收到用户
# 显式设置时也使用 Domain 0，避免本机回放前还要额外 export；显式设置的值
# 仍由公共环境原样保留。
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# 公共环境负责选择主机或机器狗上的 ROS 2 Humble 和通信实现。
set +u
# shellcheck disable=SC1090
source "$RUNTIME_SETUP"
wheeldog_source_overlay "$MODULE_NAME" required
set +u

if ! command -v ros2 >/dev/null 2>&1; then
  echo "错误：加载环境后仍未找到 ros2 命令。" >&2
  exit 2
fi

PACKAGE_PREFIX="$(ros2 pkg prefix scan_planner)"
PACKAGE_SHARE="$(ros2 pkg prefix --share scan_planner)"
PARAMS_FILE="$PACKAGE_SHARE/config/planner_params.yaml"
INSTALLED_LAUNCH="$PACKAGE_SHARE/launch/$LAUNCH_FILE"

case "$PACKAGE_PREFIX" in
  "$SCAN_PLANNER_DIR/install"/*|"$SCAN_PLANNER_DIR/install")
    ;;
  *)
    echo "错误：当前找到的 scan_planner 不是5b本地构建版本：$PACKAGE_PREFIX" >&2
    exit 2
    ;;
esac

if [[ ! -f "$PARAMS_FILE" ]]; then
  echo "错误：安装目录中未找到参数文件：$PARAMS_FILE" >&2
  echo "请重新编译5b工作空间。" >&2
  exit 2
fi

if [[ ! -f "$INSTALLED_LAUNCH" ]]; then
  echo "错误：安装目录中未找到启动文件：$INSTALLED_LAUNCH" >&2
  echo "请重新编译5b工作空间。" >&2
  exit 2
fi

if [[ "$CHECK_ONLY" -eq 1 ]]; then
  echo "5b运行环境检查通过"
  echo "工程目录：$SCAN_PLANNER_DIR"
  echo "包安装目录：$PACKAGE_PREFIX"
  echo "启动文件：$INSTALLED_LAUNCH"
  echo "参数文件：$PARAMS_FILE"
  echo "ROS_DOMAIN_ID：${ROS_DOMAIN_ID:-系统默认}"
  echo "RMW实现：${RMW_IMPLEMENTATION:-系统默认}"
  echo "实际启动节点：/scan_planner_node"
  exit 0
fi

echo "启动5b SCAN-Planner模式3局部路径规划器"
echo "启动文件：$INSTALLED_LAUNCH"
echo "参数文件：$PARAMS_FILE"
echo "输入：/relocalizing/map_frame/odometry、/lidar_points、/map_frame/global_path"
echo "输出：/map_frame/local_path"
echo "RViz开关：planner_params.yaml 中的 visualization.use_rviz（dog3强制关闭）"
echo "按 Ctrl+C 停止"

exec ros2 launch scan_planner "$LAUNCH_FILE"
