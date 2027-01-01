#!/bin/bash
# 집기 측정 1번(run) = demo.launch(headless) + [bag 녹화] + run_trials. 끝나면 이 스크립트가 띄운 프로세스를 정리한다.
#
# 사용: scripts/measure_run.sh <tag> <detector: yolo|color> <seeds: 4000:4030> <out_dir> [record: 0|1] [runner: script|policy]
#   runner=policy: 스크립트 정책 대신 tools/policy_trials.py(학습 정책 폐루프)를 돌린다.
#     policy_server.py(lerobot venv)를 먼저 띄워 둬야 한다. POLICY_ARGS 환경변수로 추가 인자(예: --duration 15).
#     pick_controller는 떠 있지만 goal을 받지 않으므로 팔을 움직이지 않는다.
#   out_dir/runs_<tag>.csv, out_dir/eval_<tag>.csv, (record=1) out_dir/bags/<tag>/ (mcap, zstd_fast)
#
# 녹화 토픽(데이터셋용, docs/lerobot_dataset.md):
#   /clock /joint_states /camera/image /camera/camera_info /arm_controller/controller_state
#   /pick/gripper_cmd /pick/events /pick/eval /pick/trial /cube_estimates /cube_truth
#   /cube_truth는 성공 판정·라벨 확인용으로만 남긴다(정책 입력에 쓰지 않는다).
tag=$1; det=$2; seeds=$3; out=$4; record=${5:-0}; runner=${6:-script}
mkdir -p "$out"
log="$out/launch_$tag.log"
source /opt/ros/jazzy/setup.bash          # setup.bash는 set -u에서 실패하므로 먼저 읽는다
source "${SEE2PICK_WS:-$HOME/see2pick_ws}/install/setup.bash"   # 컨테이너: SEE2PICK_WS=/ws
source "$(dirname "$0")/env.sh" >/dev/null
set -u
if pgrep -f 'gz sim|move_group' >/dev/null; then
  echo "다른 시뮬레이션(gz sim/move_group)이 이미 실행 중이다. 먼저 정리할 것."; exit 1
fi
rm -f "$out/eval_$tag.csv"

# LOCALIZER=cpp이면 see2pick_cpp C++ localizer(기본 py).
# EXTRA_LAUNCH: demo.launch.py에 더 넘길 인자(예: "camera_model:=realistic rectify:=true").
# 실험 E: WRIST=1이면 손목 카메라(/camera_wrist/*)를 켜고 녹화한다. N_CUBES=1이면 큐브 1개 장면.
WRIST=${WRIST:-0}; N_CUBES=${N_CUBES:-3}
wrist_arg=false; [ "$WRIST" = 1 ] && wrist_arg=true
setsid ros2 launch see2pick_bringup demo.launch.py seed:="${seeds%%[:,]*}" detector:="$det" \
  gui:=false rviz:=false evaluator:=true eval_csv:="$out/eval_$tag.csv" \
  wrist_camera:="$wrist_arg" localizer:="${LOCALIZER:-py}" ${EXTRA_LAUNCH:-} > "$log" 2>&1 &
LPID=$!
cleanup() {
  # 비대화형 bash의 백그라운드 작업은 SIGINT를 무시한다(SigIgn). rosbag2는 SIGTERM에도 bag을 닫는다.
  if [ -n "${BPID:-}" ]; then
    kill -TERM "$BPID" 2>/dev/null
    for _ in $(seq 1 30); do kill -0 "$BPID" 2>/dev/null || break; sleep 0.5; done
    kill -0 "$BPID" 2>/dev/null && echo "녹화 프로세스가 15 s 안에 끝나지 않음: $BPID"
  fi
  kill -TERM -- -"$LPID" 2>/dev/null   # 같은 이유로 INT 대신 TERM
  for _ in $(seq 1 20); do pgrep -g "$LPID" >/dev/null || break; sleep 0.5; done
  pkill -9 -g "$LPID" 2>/dev/null
  # move_group 등 다른 그룹으로 떨어져 나간 자식 정리
  pkill -9 -f 'move_group|gz sim|parameter_bridge|image_bridge|install/see2pick_[a-z]+/lib/' 2>/dev/null
  return 0
}
trap cleanup EXIT

ok=0
for _ in $(seq 1 90); do
  if grep -q "You can start planning" "$log" && grep -q "park 결과" "$log"; then ok=1; break; fi
  sleep 2
done
[ "$ok" = 1 ] || { echo "launch 준비 안 됨 ($log)"; exit 1; }
sleep 3

if [ "$record" = 1 ]; then
  mkdir -p "$out/bags"
  rm -rf "$out/bags/$tag"
  ros2 bag record --use-sim-time -s mcap --storage-preset-profile zstd_fast -o "$out/bags/$tag" \
    /clock /joint_states /camera/image /camera/camera_info /arm_controller/controller_state \
    /pick/gripper_cmd /pick/events /pick/eval /pick/trial /cube_estimates /cube_truth \
    $([ "$WRIST" = 1 ] && echo /camera_wrist/image /camera_wrist/camera_info) \
    > "$out/bag_$tag.log" 2>&1 &
  BPID=$!
  sleep 3
fi

echo "start $(date +%T)"
if [ "$runner" = policy ]; then
  # shellcheck disable=SC2086
  python3 "$(dirname "$0")/../see2pick_manipulation/tools/policy_trials.py" --seeds "$seeds" \
    --label "$tag" --out "$out/runs_$tag.csv" --n-cubes "$N_CUBES" ${POLICY_ARGS:-} 2>&1 | grep -E "^\[|Error|error"
else
  python3 "$(dirname "$0")/../see2pick_manipulation/tools/run_trials.py" --seeds "$seeds" \
    --label "$tag" --out "$out/runs_$tag.csv" --n-cubes "$N_CUBES" 2>&1 | grep "^\["
fi
echo "end $(date +%T)"
sleep 2
