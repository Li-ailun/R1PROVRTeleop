#!/usr/bin/env bash
set -Ee -o pipefail

ROOT="${1:-/home/lixiang/PROJECT/R1PROVRTeleop}"
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="${ROOT}/environment_snapshot_${STAMP}.txt"

section() {
  printf '\n\n====================================================================\n'
  printf ' %s\n' "$1"
  printf '====================================================================\n'
}

run() {
  printf '\n$ %s\n' "$*"
  bash -lc "$*" 2>&1 || true
}

{
section "R1PROVRTeleop environment snapshot"
echo "timestamp=$(date --iso-8601=seconds 2>/dev/null || date)"
echo "root=$ROOT"

section "Git"
run "cd '$ROOT' && git branch --show-current"
run "cd '$ROOT' && git rev-parse HEAD"
run "cd '$ROOT' && git status --short"
run "cd '$ROOT' && git remote -v"

section "OS / kernel"
run "cat /etc/os-release"
run "uname -a"
run "uname -m"

section "CPU / memory"
run "lscpu"
run "free -h"

section "NVIDIA GPU / driver"
run "command -v nvidia-smi"
run "nvidia-smi"
run "nvidia-smi --query-gpu=index,name,driver_version,memory.total,pci.bus_id --format=csv,noheader"

section "CUDA"
run "readlink -f /usr/local/cuda 2>/dev/null"
run "cat /usr/local/cuda/version.json 2>/dev/null"
run "command -v nvcc || true"
run "/usr/local/cuda/bin/nvcc --version 2>/dev/null || true"
run "ldconfig -p | grep -E 'libcuda.so|libcudart.so' | head -50"

section "System Python"
run "command -v python3"
run "python3 --version"
run "python3 -c 'import sys; print(sys.executable); print(sys.version); print(\"prefix=\",sys.prefix)'"

section "Isaac Python"
ISAAC_PYTHON="${ISAAC_PYTHON:-/home/lixiang/miniconda3/envs/isaaclab/bin/python}"
echo "ISAAC_PYTHON=$ISAAC_PYTHON"
if [[ -x "$ISAAC_PYTHON" ]]; then
  run "'$ISAAC_PYTHON' --version"
  run "'$ISAAC_PYTHON' -c 'import sys; print(sys.executable); print(sys.version)'"
  run "'$ISAAC_PYTHON' -c 'import isaacsim; print(isaacsim.__file__)'"
  run "'$ISAAC_PYTHON' -m pip show isaacsim 2>/dev/null"
  run "'$ISAAC_PYTHON' -m pip list | grep -Ei '^(isaac|numpy|torch|torchvision|cuda-toolkit)'"
else
  echo "[WARN] Isaac Python missing: $ISAAC_PYTHON"
fi

section "IsaacLab"
run "git -C /home/lixiang/IsaacLab rev-parse HEAD 2>/dev/null"
run "git -C /home/lixiang/IsaacLab status --short 2>/dev/null"
run "test -d /home/lixiang/miniconda3/envs/isaaclab/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble/lib && echo '[PASS] Isaac Humble ROS bridge' || echo '[FAIL] Isaac Humble ROS bridge'"

section "Compiler / build tools"
run "gcc --version | head -1"
run "g++ --version | head -1"
run "cmake --version | head -1"
run "make --version | head -1"
run "colcon version-check 2>/dev/null"
run "git --version"

section "ROS 2 Humble"
run "test -f /opt/ros/humble/setup.bash && echo '[PASS] ROS Humble setup' || echo '[FAIL] ROS Humble setup'"
run "source /opt/ros/humble/setup.bash; echo ROS_DISTRO=\$ROS_DISTRO; command -v ros2"
run "source /opt/ros/humble/setup.bash; printenv | grep -E '^(ROS|RMW|AMENT|COLCON)_' | sort"

section "Important ROS packages"
run "dpkg-query -W -f='\${Package}\t\${Version}\n' \
ros-humble-desktop \
ros-humble-ros-base \
ros-humble-controller-manager \
ros-humble-ros2-control \
ros-humble-ros2-controllers \
ros-humble-rmw-fastrtps-cpp \
ros-humble-fastrtps \
ros-humble-pinocchio \
ros-humble-xacro \
ros-humble-robot-state-publisher 2>/dev/null"

section "Core dev libraries"
run "dpkg-query -W -f='\${Package}\t\${Version}\n' \
libeigen3-dev libboost-all-dev libassimp-dev liboctomap-dev 2>/dev/null"

section "Pinocchio"
run "find /opt/ros/humble -name 'pinocchioConfig.cmake' -o -name 'pinocchio-config.cmake' 2>/dev/null | head -20"
run "source /opt/ros/humble/setup.bash; python3 -c 'import pinocchio as p; print(\"file=\",p.__file__); print(\"version=\",getattr(p,\"__version__\",\"unknown\"))'"

section "ROS Python imports"
run "source /opt/ros/humble/setup.bash; python3 -c 'import importlib; mods=[\"rclpy\",\"numpy\",\"yaml\",\"pinocchio\"]; [(lambda m: print(\"[PASS]\",m,getattr(importlib.import_module(m),\"__file__\",\"\")))(m) for m in mods]'"

MOBILE="$ROOT/fiveages_r1pro_legubiao_humble_mobile_base"
BASE="$ROOT/fiveages_r1pro_legubiao_humble"

section "Project critical files"
for f in \
  "$MOBILE/scripts/start_isaac_mobile_base.sh" \
  "$MOBILE/scripts/start_ocs2_mobile.sh" \
  "$MOBILE/scripts/source_env.sh" \
  "$MOBILE/scripts/build_overlay.sh" \
  "$MOBILE/scripts/send_waist_reference.sh" \
  "$MOBILE/config/experiment.env" \
  "$MOBILE/config/robot.mobile.yaml" \
  "$MOBILE/config/omni_mobile_humble.info"
do
  if [[ -f "$f" ]]; then
    echo "[PASS] $f"
    sha256sum "$f"
  else
    echo "[FAIL] $f"
  fi
done

section "Experiment environment"
run "sed -n '1,220p' '$MOBILE/config/experiment.env'"

section "Build / source scripts"
run "sed -n '1,220p' '$MOBILE/scripts/build_overlay.sh'"
run "sed -n '1,220p' '$MOBILE/scripts/source_env.sh'"

section "package.xml files"
run "find '$MOBILE/ros_ws/src' -name package.xml -print | sort"

section "package.xml dependency tags"
run "grep -RhoE '<(depend|build_depend|buildtool_depend|exec_depend|build_export_depend)>[^<]+' '$MOBILE/ros_ws/src'/*/package.xml 2>/dev/null | sed -E 's/<[^>]+>//' | sort -u"

section "rosdep"
run "source /opt/ros/humble/setup.bash; cd '$MOBILE'; rosdep check --from-paths ros_ws/src --ignore-src 2>&1"

section "Underlay / overlay"
run "test -f '$BASE/ros_ws/install/setup.bash' && echo '[PASS] fixed underlay' || echo '[FAIL] fixed underlay'"
run "test -f '$MOBILE/ros_ws/install/setup.bash' && echo '[PASS] mobile overlay' || echo '[FAIL] mobile overlay'"
run "source /opt/ros/humble/setup.bash; source '$BASE/ros_ws/install/setup.bash'; source '$MOBILE/ros_ws/install/setup.bash'; ros2 pkg prefix ocs2_arm_controller 2>/dev/null"

section "Dynamic linkage after sourcing underlay/overlay"
run "source /opt/ros/humble/setup.bash; source '$BASE/ros_ws/install/setup.bash'; source '$MOBILE/ros_ws/install/setup.bash'; ldd '$MOBILE/ros_ws/install/ocs2_arm_controller/lib/ocs2_arm_controller/libocs2_arm_controller.so' | grep 'not found' || echo '[PASS] no unresolved libraries in sourced environment'"

section "CppAD cache"
run "find '$MOBILE/cache/ocs2' -type f -name '*.so' -print 2>/dev/null | sort"

section "Shared USD"
USD="$BASE/vendor/robot_usds/humanoid/Galaxea_R1/env_r1pro/empty.usd"
if [[ -f "$USD" ]]; then
  echo "[PASS] $USD"
  sha256sum "$USD"
else
  echo "[FAIL] $USD"
fi

section "Runtime graph (only meaningful if running)"
run "ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp bash -lc 'source /opt/ros/humble/setup.bash; source \"$BASE/ros_ws/install/setup.bash\"; source \"$MOBILE/ros_ws/install/setup.bash\"; timeout 8s ros2 node list | sort'"
run "ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp bash -lc 'source /opt/ros/humble/setup.bash; source \"$BASE/ros_ws/install/setup.bash\"; source \"$MOBILE/ros_ws/install/setup.bash\"; timeout 8s ros2 topic list -t | sort'"
run "ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp bash -lc 'source /opt/ros/humble/setup.bash; source \"$BASE/ros_ws/install/setup.bash\"; source \"$MOBILE/ros_ws/install/setup.bash\"; timeout 8s ros2 control list_controllers 2>&1'"

section "End"
echo "snapshot=$OUT"
} | tee "$OUT"

echo
echo "[DONE] $OUT"
echo "[NOTE] Review this raw snapshot before publishing it."
