#!/usr/bin/env bash
# 安装或卸载 Jetson 桌面「MPPI 导航控制面板」单图标（自动清理旧版 6 个分散快捷方式）。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

DESKTOP_DIR=""
PROJECT_ROOT="${DEFAULT_PROJECT_ROOT}"
UNINSTALL=false
FORCE_REMOVE_LEGACY=false

usage() {
    cat >&2 <<EOF
用法: $0 [--desktop-dir <目录>] [--project-root <项目根目录>] [--force-remove-legacy] [--uninstall]
EOF
    exit 2
}

while (( $# > 0 )); do
    case "$1" in
        --desktop-dir)
            (( $# >= 2 )) || usage
            DESKTOP_DIR="$2"
            shift 2
            ;;
        --project-root)
            (( $# >= 2 )) || usage
            PROJECT_ROOT="$(cd "$2" && pwd)"
            shift 2
            ;;
        --force-remove-legacy)
            FORCE_REMOVE_LEGACY=true
            shift
            ;;
        --uninstall)
            UNINSTALL=true
            shift
            ;;
        -h|--help)
            usage
            ;;
        *)
            usage
            ;;
    esac
done

resolve_desktop_dir() {
    if [[ -n "${DESKTOP_DIR}" ]]; then
        printf '%s\n' "${DESKTOP_DIR}"
        return 0
    fi
    if command -v xdg-user-dir >/dev/null 2>&1; then
        local xdg_dir
        xdg_dir="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
        if [[ -n "${xdg_dir}" && "${xdg_dir}" != "${HOME}" && -d "${xdg_dir}" ]]; then
            printf '%s\n' "${xdg_dir}"
            return 0
        fi
    fi
    for candidate in "${HOME}/Desktop" "${HOME}/桌面"; do
        if [[ -d "${candidate}" ]]; then
            printf '%s\n' "${candidate}"
            return 0
        fi
    done
    echo "无法自动定位桌面目录（xdg-user-dir DESKTOP / ~/Desktop / ~/桌面 均不存在），请用 --desktop-dir 指定。" >&2
    return 1
}

TARGET_DESKTOP="$(resolve_desktop_dir)"
mkdir -p "${TARGET_DESKTOP}"

PANEL_LAUNCHER="${PROJECT_ROOT}/scripts/nav_panel.sh"
PANEL_DESKTOP_FILE="MPPI-Navigation-Control-Panel.desktop"

LEGACY_SHORTCUTS=(
    "00-nav-status.desktop"
    "01-start-25d-height-obstacle.desktop"
    "02-start-25d-height-jump.desktop"
    "03-stop-all-navigation.desktop"
    "04-record-bag-start.desktop"
    "05-record-bag-stop-verify.desktop"
)

if "${UNINSTALL}"; then
    for fname in "${LEGACY_SHORTCUTS[@]}"; do
        rm -f "${TARGET_DESKTOP}/${fname}"
    done
    rm -f "${TARGET_DESKTOP}/${PANEL_DESKTOP_FILE}"
    echo "已从 ${TARGET_DESKTOP} 移除 MPPI 导航控制面板图标及旧版快捷方式。"
    exit 0
fi

# 先校验并原子安装新面板图标，确认可执行/可读后再清理旧版 6 个图标，
# 避免安装失败时把原有的停止入口一并误删！
if [[ ! -x "${PANEL_LAUNCHER}" ]]; then
    echo "找不到可执行面板启动脚本: ${PANEL_LAUNCHER}（已保留原有桌面快捷方式不做删除）" >&2
    exit 1
fi
if ! bash -n "${PANEL_LAUNCHER}" >/dev/null 2>&1; then
    echo "面板启动脚本语法校验失败: ${PANEL_LAUNCHER}（已保留原有桌面快捷方式不做删除）" >&2
    exit 1
fi

PANEL_PATH="${TARGET_DESKTOP}/${PANEL_DESKTOP_FILE}"
TMP_PANEL_PATH="${TARGET_DESKTOP}/.${PANEL_DESKTOP_FILE}.tmp.$$"
trap 'rm -f "${TMP_PANEL_PATH}"' EXIT

cat > "${TMP_PANEL_PATH}" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Terminal=false
Name=MPPI 导航控制面板
Name[zh_CN]=MPPI 导航控制面板
Comment=单窗口集中操作 2.5D 导航启停、一键全停、托管录包与三栏自动验包（无冗余包装终端）
Icon=applications-system
Exec=${PANEL_LAUNCHER}
Categories=Utility;Robotics;
EOF
chmod 0755 "${TMP_PANEL_PATH}"

if [[ ! -s "${TMP_PANEL_PATH}" || ! -x "${TMP_PANEL_PATH}" ]]; then
    echo "新控制面板桌面图标写入校验失败（已保留原有桌面快捷方式不做删除）" >&2
    exit 1
fi

mv -f "${TMP_PANEL_PATH}" "${PANEL_PATH}"
trap - EXIT

if [[ ! -s "${PANEL_PATH}" || ! -x "${PANEL_PATH}" ]]; then
    echo "新控制面板桌面图标落盘校验失败: ${PANEL_PATH}（已保留原有桌面快捷方式不做删除）" >&2
    exit 1
fi

GIO_WARN=0
if command -v gio >/dev/null 2>&1; then
    if ! gio set "${PANEL_PATH}" metadata::trusted true >/dev/null 2>&1; then
        GIO_WARN=1
    fi
else
    GIO_WARN=1
fi

# 清理旧版分散图标：
# - 若 gio metadata::trusted 写入成功（桌面会话已授权可直接双击启动）或显式指定 --force-remove-legacy，
#   则清理全部 6 个旧图标，只留单一控制面板图标；
# - 若 gio 不可用/写入失败（尚未确认新面板能在当前桌面直接打开），保留 03-stop-all-navigation.desktop
#   作为备用全停入口，避免在确认新图标可启动前撤掉原有紧急停止入口！
for fname in "${LEGACY_SHORTCUTS[@]}"; do
    if (( GIO_WARN )) && ! "${FORCE_REMOVE_LEGACY}" && [[ "${fname}" == "03-stop-all-navigation.desktop" ]]; then
        continue
    fi
    rm -f "${TARGET_DESKTOP}/${fname}"
done

echo "已安装单窗口控制面板图标到: ${PANEL_PATH}"
if (( GIO_WARN )) && ! "${FORCE_REMOVE_LEGACY}"; then
    echo "提示：当前会话无桌面 DBus/GVFS 上下文，gio metadata::trusted 未能自动写入。" >&2
    echo "      已保留 03-stop-all-navigation.desktop 作为备用全停入口；请在桌面右键新面板图标选择「允许启动」并确认可正常打开后，" >&2
    echo "      在桌面终端重跑本脚本（或传 --force-remove-legacy）移除备用旧图标。" >&2
else
    echo "（已同步清理旧版 6 个分散桌面图标；2D 启动按钮在冷启动验收前保持面板内灰显禁用。）"
fi
