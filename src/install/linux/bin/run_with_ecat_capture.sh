#!/bin/bash
# EtherCAT 分段常录·正门包装脚本（一条命令：先抓包 → run.sh 正门 → 收尾停抓）
# 对应总线观测体系实时显示方案（robot-bus-observatory #9）：
#   10s 一段 + closed_files.txt 封口清单，观测机经 SMB 按行消费做健康度窗口刷新。
#
# 设计口径（为什么包 run.sh 而不是自己拉 aimrt_main）:
#   - GitHub 基线正门 = run.sh -> run_main.sh（preflight 三路门禁 / RT 验证 / 下使能回收）
#     自己拉 aimrt_main 会绕过全部门禁 —— 真机不可接受; 本脚本只在外面套抓包, 正门零改动
#   - 先抓包再启动 = pre 模式语义: INIT 前开抓, 握手八项判定依赖配置段 (DATA_INDEX 铁律)
#   - 若只要稳态段(中途才开始录/长录省磁盘): 不用本脚本, 直接手工 dumpcap 命令, 见 runbook
#
# 用法:
#   ./run_with_ecat_capture.sh         # 开始: 先抓包, 再走 run.sh 正门; 程序退出后自动停抓
#   Ctrl+C 停止: run_main.sh 优雅回收(含下使能), 本脚本随后停抓收尾
#
# 环境变量:
#   ECAT_MAX_MINUTES=30    录制时长上限(分钟), 0=不限; 到时只停抓冻结数据(程序继续跑)
#                          演示/伴随显示场景请 ECAT_MAX_MINUTES=0, 否则 30min 后页面出假缺口
#   ECAT_CPUS=""           可选: dumpcap 钉核(如 "0-3" 钉管家核); 默认不钉
#
# 产物(一次运行一个文件夹): log/ecat_captures/run_<启动时间>/
#   ecat_master.pcapng_00001_<ts>.pcapng   10s 一段, dumpcap 多文件无缝轮换
#   closed_files.txt                       已封口段清单(逐行追加, 观测机按行读取)
#   dumpcap_stderr.log                     dumpcap 诊断输出(stderr 单独落盘, 免观测机过滤)
#
# 口径说明:
#   - 分段对抖动判断零影响: 时间戳内核逐帧打、先于写文件(#9 定稿); 时间戳类型
#     adapter_unsynced(网卡硬件时钟, 提示词 §1.3 基准) — 与内核 journal 同源, 日志↔抓包可精确互证(C05.1)
#   - EtherCAT 数据率约 2MB/s(30min≈3.6GB); BPF 只抓 EtherType 0x88A4
#   - dumpcap 免 sudo(setcap 一次性授权); 抓包纯被动, 不碰 SOEM/OD, 零主程序负载
#   - 网口名从 cfg 解析: x1_cfg.yaml -> DcuDriverModule cfg_file_path -> ethercat.ifname
#     (优先 checks/cfg_helper.py, 缺失时 awk 降级)

set -u
# 注意: 禁止开启 set -m，保持 run.sh/run_main.sh/aimrt_main 在前台进程组以响应 Ctrl+C
trap ':' INT

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}" || exit 1
# ROS 环境由 run_main.sh 正门统一维护 (local_setup 只此一份, 见 run.sh 头注释), 此处不再 source:
# build/ 布局实测: set -u 下 ROS local_setup.bash 报 AMENT_TRACE_SETUP_FILES unbound variable
# 直接杀死脚本 (set -u 的 unbound 是 shell 级退出, 2>/dev/null || true 救不了); bin/ 布局亦无需
# source ./ros2_setup.sh 2>/dev/null || true

TIMESTAMP=$(date "+%Y%m%d_%H%M%S")
CAP_DIR="./log/ecat_captures/run_${TIMESTAMP}"     # 一次运行一个文件夹
PCAP_PREFIX="${CAP_DIR}/ecat_master.pcapng"        # dumpcap 多文件模式自动加序号+时间戳
CLOSED_LIST="${CAP_DIR}/closed_files.txt"          # printname 输出: 已封口文件清单(stdout)
STDERR_LOG="${CAP_DIR}/dumpcap_stderr.log"         # dumpcap 诊断输出(stderr, 单独落盘)
ECAT_MAX_MINUTES="${ECAT_MAX_MINUTES:-30}"
ECAT_CPUS="${ECAT_CPUS:-}"

echo "[ECAT] 分段常录+正门启动: 10s/段, 封口清单 closed_files.txt (#9)"

TIMEOUT_STR="不限"
[ "${ECAT_MAX_MINUTES}" -gt 0 ] 2>/dev/null && TIMEOUT_STR="${ECAT_MAX_MINUTES}min"
echo "[ECAT] 时长上限: ${TIMEOUT_STR} (演示期建议 ECAT_MAX_MINUTES=0)"

# ---- 1. 网口解析: x1_cfg.yaml -> DcuDriverModule cfg_file_path -> ethercat.ifname ----
TOP_CFG="./cfg/x1_cfg.yaml"
[ -f "${TOP_CFG}" ] || { echo "[ECAT] 错误: 找不到 ${TOP_CFG}, 确认在部署目录(bin/)下"; exit 1; }

DCU_CFG=""
HELPER="./checks/cfg_helper.py"
if [ -f "${HELPER}" ] && command -v python3 >/dev/null 2>&1; then
    DCU_CFG=$(python3 "${HELPER}" module-cfg "${TOP_CFG}" DcuDriverModule 2>/dev/null || true)
fi
if [ -z "${DCU_CFG}" ] || [ ! -f "${DCU_CFG}" ]; then
    DCU_CFG=$(awk '/- name: DcuDriverModule/{f=1} f && /cfg_file_path:/{sub(/#.*/,""); print $2; exit}' "${TOP_CFG}")
fi
if [ -z "${DCU_CFG}" ] || [ ! -f "${DCU_CFG}" ]; then
    echo "[ECAT] 错误: 无法解析 DcuDriverModule cfg_file_path"
    exit 1
fi

IFNAME=""
if [ -f "${HELPER}" ] && command -v python3 >/dev/null 2>&1; then
    IFNAME=$(python3 "${HELPER}" get "${DCU_CFG}" ethercat.ifname 2>/dev/null || true)
fi
if [ -z "${IFNAME}" ]; then
    IFNAME=$(awk '/^ethercat:/{f=1} f && /ifname:/{sub(/#.*/,""); print $2; exit}' "${DCU_CFG}")
fi
if [ -z "${IFNAME}" ] || ! ip link show "${IFNAME}" >/dev/null 2>&1; then
    echo "[ECAT] 错误: 网口 ${IFNAME} 解析失败或不存在"
    exit 1
fi
echo "[ECAT] EtherCAT 网口: ${IFNAME}"

# ---- 2. dumpcap 检查与授权(免 sudo) ----
DUMPCAP_BIN="$(command -v dumpcap || true)"
if [ -z "${DUMPCAP_BIN}" ]; then
    echo "[ECAT] 错误: 请先安装 dumpcap: sudo apt install wireshark-common"
    exit 1
fi
sudo setcap cap_net_raw,cap_net_admin=ep "${DUMPCAP_BIN}"

# ---- 3. 先抓包(pre 模式: INIT 前开抓) ----
mkdir -p "${CAP_DIR}"

RUN_CMD=(dumpcap --time-stamp-type adapter_unsynced -i "${IFNAME}" -f "ether proto 0x88a4" -b duration:10 -b printname:stdout -w "${PCAP_PREFIX}")
if [ -n "${ECAT_CPUS}" ]; then
    RUN_CMD=(taskset -c "${ECAT_CPUS}" "${RUN_CMD[@]}")
fi

setsid "${RUN_CMD[@]}" > "${CLOSED_LIST}" 2> "${STDERR_LOG}" </dev/null &
DC_PID=$!
echo "[ECAT] 包装脚本 PID=$$, 抓包 dumpcap PID=${DC_PID}, 网口 ${IFNAME}, 分段 10s/文件"
echo "[ECAT] 封口清单: ${CLOSED_LIST}"
echo "[ECAT] 产物目录: ${CAP_DIR}"

# ---- 4. 时长上限看护: 到时只停抓冻结数据, 程序继续跑 ----
TIMER_PID=""
if [ "${ECAT_MAX_MINUTES}" -gt 0 ] 2>/dev/null; then
    (
        sleep "$((ECAT_MAX_MINUTES * 60))"
        if kill -0 "${DC_PID}" 2>/dev/null; then
            kill "${DC_PID}" 2>/dev/null
        fi
    ) </dev/null >/dev/null 2>&1 &
    TIMER_PID=$!
fi

stop_capture() {
    if [ -n "${TIMER_PID}" ]; then pkill -P "${TIMER_PID}" 2>/dev/null; kill -9 "${TIMER_PID}" 2>/dev/null; fi
    if kill -0 "${DC_PID}" 2>/dev/null; then
        kill -INT "${DC_PID}" 2>/dev/null    # SIGINT: dumpcap 优雅停, 刷净缓冲再关文件
        sleep 1
        kill -0 "${DC_PID}" 2>/dev/null && kill "${DC_PID}" 2>/dev/null
    fi
    wait "${DC_PID}" 2>/dev/null
    echo ""
    echo "[ECAT][$(date +%s.%N)] 录制停止, 产物:"
    ls -lh "${CAP_DIR}" 2>/dev/null
    echo "[ECAT][$(date +%s.%N)] 已封口段数: $(grep -c '\.pcapng' "${CLOSED_LIST}" 2>/dev/null || echo 0)"
}
trap stop_capture EXIT

# ---- 5. 走正门启动控制程序 (run.sh -> run_main.sh: 门禁/RT验证/下使能回收全保留) ----
echo "[ECAT] 启动控制程序 (run.sh 正门)..."
bash ./run.sh --cfg ./cfg/x1_cfg.yaml
RC=$?
echo "[ECAT] 控制程序退出 (code=${RC}), 停止抓包..."

# ---- 6. 收尾停抓 ----
# (脚本退出时 EXIT trap 触发 stop_capture)
exit "${RC}"
