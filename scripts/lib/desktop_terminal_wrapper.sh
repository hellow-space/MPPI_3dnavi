#!/usr/bin/env bash
# 桌面快捷方式固定包装器：落盘完整输出与退出码，所有锁释放后在交互终端等待回车防闪退。
set -uo pipefail

if (( $# < 2 )); then
    echo "用法: $0 <action_tag> <nav_ctl_args...>" >&2
    exit 2
fi

ACTION_TAG="$1"
shift

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
STATE_ROOT="${MPPI_NAV_CTL_STATE_DIR:-${XDG_STATE_HOME:-$HOME/.local/state}/mppi_nav_ctl}"
LOG_DIR="${STATE_ROOT}/logs"
mkdir -p "${LOG_DIR}"
chmod 700 "${STATE_ROOT}" 2>/dev/null || true

STAMP="$(date +'%Y%m%d_%H%M%S')"
SAFE_TAG="${ACTION_TAG//[^A-Za-z0-9_-]/_}"
LOG_FILE="${LOG_DIR}/${STAMP}_${SAFE_TAG}.log"
STATUS_FILE="${LOG_DIR}/${STAMP}_${SAFE_TAG}.exit"

{
    echo "[$(date --iso-8601=seconds)] action=${ACTION_TAG} args=$*"
    echo "project_root=${PROJECT_ROOT}"
    echo "----------------------------------------------------------------------"
} > "${LOG_FILE}"

# nav_ctl.sh 内部使用毫秒级短锁并在返回前完全释放，此处等待回车绝不会阻塞其他停止/状态操作。
"${PROJECT_ROOT}/scripts/nav_ctl.sh" "$@" 2>&1 | tee -a "${LOG_FILE}"
EXIT_CODE="${PIPESTATUS[0]}"
printf '%s\n' "${EXIT_CODE}" > "${STATUS_FILE}"

echo "" | tee -a "${LOG_FILE}"
echo "----------------------------------------------------------------------" | tee -a "${LOG_FILE}"
echo "退出码: ${EXIT_CODE}  |  完整日志已保存: ${LOG_FILE}" | tee -a "${LOG_FILE}"

if [[ -t 0 && "${MPPI_DESKTOP_NO_PAUSE:-0}" != "1" ]]; then
    read -r -p "执行结束，按回车键关闭窗口..." _ || true
fi

exit "${EXIT_CODE}"
