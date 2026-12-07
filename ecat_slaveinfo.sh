#!/bin/bash
# 读取 EtherCAT 从站信息 (基于 SOEM slaveinfo)
# 用法: bash ecat_slaveinfo.sh [网口] [选项]
#   网口默认 enp2s0; 加 -map 打印 PDO 映射详情
# 注意: 运行前必须停止 aimrt 主程序(独占总线), 需要 sudo 打开原始套接字

IFNAME="${1:-enp2s0}"
shift 2>/dev/null
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN="$SCRIPT_DIR/build/tools/slaveinfo"

# 检查主程序是否在运行，独占总线会导致扫描失败或总线紊乱
if pgrep -f "aimrt_main|x1_infer" >/dev/null 2>&1; then
  echo "[ERROR] 检测到主程序仍在运行, 先停止: pkill -f aimrt_main"
  pgrep -af "aimrt_main|x1_infer"
  exit 1
fi

if [ ! -x "$BIN" ]; then
  echo "[ERROR] 找不到 $BIN, 先编译:"
  echo "  gcc -O2 -o build/tools/slaveinfo \\"
  echo "    src/module/dcu_driver_module/xyber_controller/third_party/soem/test/linux/slaveinfo/slaveinfo.c \\"
  echo "    -I<soem>/soem -I<soem>/osal -I<soem>/osal/linux -I<soem>/oshw/linux build/libsoem.a -lpthread -lrt -lm"
  exit 1
fi

echo "== EtherCAT slave scan on $IFNAME =="
sudo "$BIN" "$IFNAME" "$@"
