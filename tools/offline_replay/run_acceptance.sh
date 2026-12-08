#!/bin/bash
# Offline acceptance replay for the F1 100Hz models (ControlModule-only).
# Usage: run_acceptance.sh <deploy workspace root> <tools dir> [long]
#   env REPLAY_OUT_DIR overrides output root (default <root>/replay_out)
set +u
ROOT="${1:?workspace root with build/install}"
TOOLS="${2:?tools/offline_replay dir}"
MODE="${3:-}"
BIN="$ROOT/build/install/bin"
ROSENV=/home/robot/Anaconda/envs/F1/ros_humble
PY="$ROSENV/bin/python3"
OUTROOT="${REPLAY_OUT_DIR:-$ROOT/replay_out}"
export ROS_DOMAIN_ID="${RDID:-42}"
# 服务器 20.04 的 glibc 2.31 无法加载仓库预编译的 libruckig.so(需 2.32+)；
# 用本机编译的同 SONAME 版本(/usr/local/lib, 仅需 GLIBC<=2.15)做一个隔离目录，
# 避免把 /usr/local/lib 整目录放入路径从而遮蔽部署自带的 onnxruntime 1.19.2。
RUCKIG_COMPAT="${TMPDIR:-/tmp}/f1_ruckig_compat"
mkdir -p "$RUCKIG_COMPAT"
ln -sf /usr/local/lib/libruckig.so "$RUCKIG_COMPAT/libruckig.so"
export LD_LIBRARY_PATH="$RUCKIG_COMPAT:$ROSENV/lib:$BIN/../lib:${LD_LIBRARY_PATH:-}"
source "$BIN/ros2_source.sh" 2>/dev/null || true
for pkg in my_ros2_proto ros2_plugin_proto aimrt_msgs; do
  s="$BIN/../share/$pkg/local_setup.bash"
  [ -f "$s" ] && source "$s"
done

# 清理本工作区遗留的 aimrt_main（按 cwd 精确匹配，避免误杀其它会话）
cleanup_app() {
  for pid in $(pgrep -f 'aimrt_main' 2>/dev/null); do
    cwd=$(readlink "/proc/$pid/cwd" 2>/dev/null)
    [ "$cwd" = "$BIN" ] && kill -9 "$pid" 2>/dev/null
  done
}
cleanup_app
rm -rf "$BIN/test_logs/data_csv"
mkdir -p "$OUTROOT"
cp "$TOOLS/replay_100hz.yaml" "$BIN/cfg/replay_100hz.yaml"

for MODEL in r11_6000 r13_1500 r13_2000 r14_6000 r15_A_8500 r18_7500; do
  DIR="$OUTROOT/$MODEL"
  rm -rf "$DIR"; mkdir -p "$DIR" "$DIR/diag" "$DIR/tm"
  "$PY" "$TOOLS/set_model.py" --yaml "$BIN/cfg/control_module/rl_x1.yaml" --model "$MODEL" || exit 1
  echo "MARK $MODEL start $(date +%H:%M:%S)"
  ( cd "$BIN" && exec ./aimrt_main --cfg_file_path=./cfg/replay_100hz.yaml ) > "$DIR/aimrt.log" 2>&1 &
  APP_PID=$!
  sleep 2.0
  "$PY" "$TOOLS/replay_feeder_100hz.py" "$DIR/joint_cmd.csv" "$DIR/summary.json" $MODE > "$DIR/feeder.log" 2>&1
  sleep 0.4
  kill -TERM "$APP_PID" 2>/dev/null
  for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$APP_PID" 2>/dev/null || break; sleep 0.2; done
  kill -9 "$APP_PID" 2>/dev/null || true
  wait "$APP_PID" 2>/dev/null
  sleep 0.5
  cleanup_app
  for f in "$BIN"/test_logs/data_csv/walk_diag_*.csv; do
    [ -f "$f" ] && mv "$f" "$DIR/diag/"
  done
  for f in "$BIN"/test_logs/data_csv/t_m/tm_obs_input_*.bin; do
    [ -f "$f" ] && mv "$f" "$DIR/tm/"
  done
  rm -rf "$BIN/test_logs/data_csv"
  echo "MARK $MODEL done $(date +%H:%M:%S)"
done
echo "MARK ALL DONE $(date +%H:%M:%S)"