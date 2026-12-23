#!/bin/bash
# run_with_diag_evidence.sh — 排障证据留存包装（一条命令：before 采集 → 抓包+正门 → after 归档）
#
# 对应《基准信息及约束 V1.4》（docs/排查问题提示词.txt）的留存要求，设计定稿见
# docs/排障证据留存清单-评审稿.md。逐节对应关系：
#   §1.3 基准工具  → 调用 run_with_ecat_capture.sh（dumpcap adapter_unsynced + ethtool）
#   C04 五项上下文 → manifest.txt（时间/节点对象/工具命令/运行条件/路径）
#   C04.1 基线     → ethtool before/after 两点
#   C05 证据可复现 → console/框架日志/journal/cfg快照/运行体指纹
#   C05.1 互证     → adapter_unsynced 同源时间轴 + manifest 时间锚点
#   C06 权限边界   → 全程只读采集；core 配置只检测告警不代设；正门零改动
#
# 组合结构:
#   run_with_diag_evidence.sh        ← 本脚本: before 采集 → 调观测包装 → after 归档
#     └─ run_with_ecat_capture.sh    ← 已有: EtherCAT 分段抓包 + run.sh 正门
#          └─ run.sh / run_main.sh   ← 正门: 门禁/RT验证/console双写/下使能回收
#
# 用法（在部署目录 build/ 下）:
#   ./run_with_diag_evidence.sh                  # 证据+抓包+正门, 一条命令
#   ECAT_MAX_MINUTES=0 ./run_with_diag_evidence.sh  # 常录不限时长（透传给内层）
#
# 产物(一次运行一个证据目录, 单目录拷走即完整档案):
#   log/diag_runs/run_<ts>/
#     ecat_master.pcapng_* closed_files.txt dumpcap_stderr.log   # 抓包(内层产物)
#     console_run_*.log x1_rl_ctrl.log                            # 终端+框架日志
#     journal_events.txt                                          # 内核 segfault/trap/oom 流
#     manifest.txt                                                # 会话参数/构建指纹/core预检/时间锚点
#     ethtool_before.txt ethtool_after.txt cfg_snapshot/          # 基线+配置快照
#     diag_run_console.log                                        # 本脚本自身执行留痕

set -u
# 注意: 禁止开启 set -m，否则内层 run_main.sh/aimrt_main 会脱离前台进程组导致 Ctrl+C 无效

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}" || exit 1
PROJECT_ROOT="$(cd .. 2>/dev/null && pwd)"

TIMESTAMP=$(date "+%Y%m%d_%H%M%S")
START_EPOCH=$(date +%s)
START_ISO=$(date "+%F %T %Z")
DIAG_DIR="./log/diag_runs/run_${TIMESTAMP}"
mkdir -p "${DIAG_DIR}/cfg_snapshot"

# 本脚本自身输出留痕（before/after 过程可追溯）——console_run 由正门承担, 此处是外层
exec > >(tee -i -a "${DIAG_DIR}/diag_run_console.log") 2>&1

echo "[DIAG] 排障证据留存启动: 产物目录 ${DIAG_DIR}"
echo "[DIAG] 开抓锚点: epoch=${START_EPOCH} iso=${START_ISO}"
echo "[DIAG] 包装脚本 PID=$$ (Ctrl+C 可直接优雅停机并卸载电机+停抓包)"
echo "[DIAG] 若终端 Ctrl+C 异常无响应，可在另一终端执行:"
echo "[DIAG]   优雅停机(推荐): pkill -TERM -f 'run_main.sh'"
echo "[DIAG]   查看全部相关进程: ps -eo pid,ppid,pgid,stat,args | grep -E 'run_with_|run_main|aimrt_main|dumpcap|tee ' | grep -v grep"
echo "[DIAG]   强制全清(仅兜底，电机不卸力): pkill -9 -f 'run_with_diag_evidence|run_with_ecat_capture|run_main.sh|aimrt_main|dumpcap'"

STOP_DONE=""
DLOG(){ printf '%s\n' "$*" >> "${DIAG_DIR}/diag_run_console.log"; }

stop_diag() {
    # 重入锁: EXIT/INT/TERM/HUP 都挂本函数, 只跑一遍
    [ -n "${STOP_DONE}" ] && return
    STOP_DONE=1
    DLOG "[DIAG][$(date +%s.%N)] 收尾开始 (run.sh 退出码 RC=${DIAG_RC:-中断})"

    # ---- C06: 确保正门链优雅退出 ----
    # Ctrl+C 组播会被断管连锁破坏(tee 先死→下游 SIGPIPE), 组播可能漏掉 run_main —— 补发
    # 一次 SIGINT 给正门, 让它走 trap cleanup → aimrt Shutdown → 下使能; 只发一次不打断 cleanup
    RM_PID=$(pgrep -f 'run_main.sh' 2>/dev/null | head -1)
    [ -n "${RM_PID}" ] && kill -INT "${RM_PID}" 2>/dev/null
    RM_WAIT=0
    while pgrep -f 'run_main.sh' >/dev/null 2>&1 && [ "${RM_WAIT}" -lt 45 ]; do
        sleep 1; RM_WAIT=$((RM_WAIT+1))
    done
    # run_main 已死但 aimrt 孤儿残留时, 补 SIGINT(rclcpp handler → Shutdown), 不 SIGKILL
    if pgrep -x aimrt_main >/dev/null 2>&1; then
        pkill -INT -x aimrt_main 2>/dev/null
        sleep 5
    fi
    if pgrep -f 'run_main.sh|aimrt_main' >/dev/null 2>&1; then
        DLOG "[DIAG][WARN] run_main/aimrt_main 未退出 —— 电机可能未下使能, 请人工确认!"
    fi

    END_EPOCH=$(date +%s)
    END_ISO=$(date "+%F %T %Z")
    DLOG "[DIAG] 停锚点: epoch=${END_EPOCH} iso=${END_ISO}"
    echo "end_epoch=${END_EPOCH}" >> "${MANIFEST}"
    echo "end_iso=${END_ISO}"     >> "${MANIFEST}"
    echo "run_exit_code=${DIAG_RC:-中断}" >> "${MANIFEST}"

    # ---- C05: 内核事件流, 收尾按窗口查询提取（运行期零新增负载） ----
    # 窗口终点在内层停抓之后 → 含 left promiscuous。过滤词含 igc/enp2s0/hang/reset/link:
    # encos 掉站时主站口链路不翻（掉的是 DCU→encos 段, DCU 环回, enp2s0 link 常亮）, link
    # 日志抓不到掉站本身 — 留它抓的是 igc 网卡自身 hang/reset（"Detected Hardware Unit
    # Hang"）, 这类与掉站长得像, 在场可排除; 链路级掉站证词由 pcapng WKC 轨迹承担（C05.1）
    JRAW="${DIAG_DIR}/journal_events.txt"
    if command -v journalctl >/dev/null 2>&1; then
        journalctl -k --since "@${START_EPOCH}" --until "@${END_EPOCH}" \
            | grep -iE 'segfault|trap|general protection|oom|out of memory|killed process|igc|enp2s0|hang|reset|link' \
            > "${JRAW}" || true
        [ -s "${JRAW}" ] || echo "（窗口内无匹配内核事件）" >> "${JRAW}"
        DLOG "[DIAG] 内核事件流已提取: $(grep -c . "${JRAW}" 2>/dev/null || echo 0) 行"
    else
        echo "journalctl 不可用" > "${JRAW}"
    fi

    # ---- C04.1: ethtool after（累计计数器结束值） ----
    ethtool -S "${IFNAME:-enp2s0}" > "${DIAG_DIR}/ethtool_after.txt" 2>&1 || true

    # ---- C05: 证据归档（内层已退, 产物完整后再拷, 输出走 DLOG 不经 tee） ----
    # 只拷本次窗口内新建的 run 目录 —— 历史 run_<ts> 留在 ecat_captures 原处, 不进证据目录
    find ./log/ecat_captures -maxdepth 1 -type d -name 'run_*' -newermt "@${START_EPOCH}" \
        -exec cp -r -t "${DIAG_DIR}/" {} + 2>/dev/null || DLOG "[DIAG][WARN] 抓包产物归档失败, 请手工从 ./log/ecat_captures/ 补"
    find ./log -maxdepth 1 -name 'console_run_*.log' -newermt "@${START_EPOCH}" \
        -exec cp -t "${DIAG_DIR}" {} + 2>/dev/null || true
    [ -f ./log/x1_rl_ctrl.log ] && cp ./log/x1_rl_ctrl.log "${DIAG_DIR}/" 2>/dev/null || true

    DLOG "[DIAG] 收尾完成, 证据目录: ${DIAG_DIR}"
    ls -lh "${DIAG_DIR}" 2>/dev/null | while IFS= read -r l; do DLOG "$l"; done
}

trap ':' INT
trap stop_diag EXIT TERM HUP

# ================= before 采集 =================

# ---- 网口解析（与内层同款逻辑, manifest 记录解析结果） ----
TOP_CFG="./cfg/x1_cfg.yaml"
DCU_CFG=""
HELPER="./checks/cfg_helper.py"
if [ -f "${HELPER}" ] && command -v python3 >/dev/null 2>&1; then
    DCU_CFG=$(python3 "${HELPER}" module-cfg "${TOP_CFG}" DcuDriverModule 2>/dev/null || true)
fi
[ -n "${DCU_CFG}" ] || DCU_CFG=$(awk '/- name: DcuDriverModule/{f=1} f && /cfg_file_path:/{sub(/#.*/,""); print $2; exit}' "${TOP_CFG}" 2>/dev/null)
IFNAME=""
if [ -f "${HELPER}" ] && command -v python3 >/dev/null 2>&1 && [ -f "${DCU_CFG}" ]; then
    IFNAME=$(python3 "${HELPER}" get "${DCU_CFG}" ethercat.ifname 2>/dev/null || true)
fi
[ -n "${IFNAME}" ] || IFNAME=$(awk '/^ethercat:/{f=1} f && /ifname:/{sub(/#.*/,""); print $2; exit}' "${DCU_CFG}" 2>/dev/null)
echo "[DIAG] 网口解析: ${IFNAME:-解析失败}"

# ---- C04①②③④: manifest（会话参数/构建指纹/core预检/运行条件/时间锚点） ----
MANIFEST="${DIAG_DIR}/manifest.txt"
{
    echo "=== 采集时间 (C04①) ==="
    echo "start_epoch=${START_EPOCH}"
    echo "start_iso=${START_ISO}"
    echo
    echo "=== 采集节点及对象 (C04② / §0.1) ==="
    echo "machine=$(hostname 2>/dev/null)"
    echo "top_cfg=${TOP_CFG}"
    echo "ifname=${IFNAME:-解析失败} carrier=$(cat /sys/class/net/${IFNAME:-enp2s0}/carrier 2>/dev/null || echo unknown)"
    if [ -d "${PROJECT_ROOT}/.git" ] && command -v git >/dev/null 2>&1; then
        echo "git_branch=$(git -C "${PROJECT_ROOT}" branch --show-current 2>/dev/null)"
        echo "git_head=$(git -C "${PROJECT_ROOT}" log --oneline -1 2>/dev/null)"
        echo "git_dirty_files=$(git -C "${PROJECT_ROOT}" status -s 2>/dev/null | grep -c . || echo 0)"
    else
        echo "git=部署目录无 .git, 分支信息以部署清单为准"
    fi
    echo "--- 运行体指纹 (C05: 运行体≠源码, 指纹确认) ---"
    for f in ./aimrt_main ./libpkg1.so ./libaimrt_ros2_plugin.so; do
        if [ -f "$f" ]; then
            echo "artifact $f: sha256=$(sha256sum "$f" 2>/dev/null | awk '{print $1}') mtime=$(date -r "$f" "+%F %T" 2>/dev/null)"
        else
            echo "artifact $f: 缺失"
        fi
    done
    [ -f ./libpkg1.so ] && echo "libpkg1_compile_stamp=$(strings ./libpkg1.so 2>/dev/null | grep 'Compiled in' | grep -v '%' | head -1)"
    echo
    echo "=== 采集工具及命令 (C04③) ==="
    echo "wrapper=${BASH_SOURCE[0]}"
    echo "inner=run_with_ecat_capture.sh (dumpcap 分段抓包 + run.sh 正门)"
    echo "ECAT_MAX_MINUTES=${ECAT_MAX_MINUTES:-30}(透传内层) ECAT_CPUS=${ECAT_CPUS:-}"
    echo "journal_extract=journalctl -k --since @${START_EPOCH} | grep -iE 'segfault|trap|general protection|oom|killed|igc|enp2s0|hang|reset|link'"
    echo
    echo "=== 系统运行条件 (C04④) ==="
    echo "uptime=$(uptime 2>/dev/null)"
    echo "mem=$(free -h 2>/dev/null | awk '/Mem:/{print}')"
    echo "--- core dump 预检 (C06: 只检测告警, 不代设) ---"
    CORE_PATTERN=$(cat /proc/sys/kernel/core_pattern 2>/dev/null)
    ULIMIT_C=$(ulimit -c 2>/dev/null)
    GETCAP=$(getcap ./aimrt_main 2>/dev/null)
    echo "core_pattern=${CORE_PATTERN:-unknown}"
    echo "ulimit_c=${ULIMIT_C:-unknown}"
    echo "aimrt_main_filecap=${GETCAP:-无}"
    case "${CORE_PATTERN}" in '|'*) echo "[DIAG][WARN] core_pattern 为管道 helper (${CORE_PATTERN%% *}), 崩溃 core 不落文件";; esac
    [ "${ULIMIT_C:-0}" = "0" ] && echo "[DIAG][WARN] ulimit -c = 0, 崩溃不产 core"
    [ -n "${GETCAP}" ] && echo "[DIAG][WARN] aimrt_main 带 file capability → dumpable=0, 默认崩溃无 core (2026-12-10 实证)"
    echo
    echo "=== 运行体配置快照 (C05 可复现) ==="
    grep -h 'cfg_file_path' "${TOP_CFG}" 2>/dev/null | sed 's/^ *//' >> /tmp/.diag_cfgs.$$ 2>/dev/null || true
    echo "cfg_snapshot/ 见目录 (顶层 cfg + 全部 cfg_file_path 副本)"
} > "${MANIFEST}" 2>&1

# ---- cfg 快照 (C05 可复现: 当时用什么配置跑) ----
cp "${TOP_CFG}" "${DIAG_DIR}/cfg_snapshot/" 2>/dev/null || true
while IFS= read -r line; do
    CF=$(echo "${line}" | awk '{print $2}')
    [ -f "${CF}" ] && cp "${CF}" "${DIAG_DIR}/cfg_snapshot/" 2>/dev/null || true
done < /tmp/.diag_cfgs.$$ 2>/dev/null || true
rm -f /tmp/.diag_cfgs.$$

# ---- C04.1: ethtool before（累计计数器初始值） ----
ethtool -S "${IFNAME:-enp2s0}" > "${DIAG_DIR}/ethtool_before.txt" 2>&1 || true

echo "[DIAG] before 采集完成: manifest + cfg_snapshot + ethtool_before"

# ================= 抓包 + 正门（内层, 零改动复用） =================
echo "[DIAG] 交由 run_with_ecat_capture.sh (dumpcap 分段 + run.sh 正门)..."
bash ./run_with_ecat_capture.sh
DIAG_RC=$?
echo "[DIAG] 内层退出 code=${DIAG_RC}"

# EXIT trap 触发 stop_diag 收尾
