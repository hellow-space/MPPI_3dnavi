"""Unified CLI entrypoint for nav_ctl (start / stop / status / record / verify-bag)."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
from typing import List, Optional

from .bag_recorder import BagRecorderManager
from .bag_verifier import BagVerifier, format_report_text
from .stack_manager import StackManager
from .state_lock import LockBusyError, StateStore, utc_now_iso


def _default_project_root() -> Path:
    env_root = os.environ.get("MPPI_PROJECT_ROOT")
    if env_root:
        return Path(env_root).resolve()
    return Path(__file__).resolve().parents[2]


def _print_status_human(data: dict) -> None:
    st = data["persisted_state"]
    live = data["live"]
    ros = data["ros"]
    print("======================================================================")
    print(f"MPPI 导航与录包状态总览  ({utc_now_iso()})")
    print("----------------------------------------------------------------------")
    print(
        f"受管阶段: {st['phase']}  |  模式: {st['profile'] or '无'}  |  定位后端: {st['livo_mode']}"
        + (f" ({st['livo_build_id']})" if st.get("livo_build_id") else "")
    )
    if st.get("fault_reason"):
        print(f"故障锁存: {st['fault_reason']}")
    print(
        f"ROS 域: ROS_DOMAIN_ID={ros['ros_domain_id']}  |  RMW={ros['rmw_implementation']}  |  剩余磁盘: {live['disk_free_gb']:.2f} GB"
    )
    print("----------------------------------------------------------------------")
    print(f"活跃导航 tmux 会话 : {live['nav_tmux_sessions'] or '无'}")
    print(f"活跃定位 tmux 会话 : {live['livo_tmux_sessions'] or '无'}")
    print(f"高程图容器运行中   : {'是 (elevation_env)' if live['elevation_container_running'] else '否'}")
    print(
        f"受管录包运行中     : {'是 (mppi_bag_record -> ' + str((st.get('owned') or {}).get('active_bag_dir') or '') + ')' if live['recorder_tmux_running'] else '否'}"
    )
    if live["unclaimed_resources"]:
        print(f"非本工具认领资源   : {live['unclaimed_resources']} (stop --adopt-legacy 可显式接管关闭)")
    print("----------------------------------------------------------------------")
    if not ros["probe_ok"]:
        print(f"ROS 图探针: 异常 ({ros['error']})")
    else:
        pubs = ros["cmd_vel_publishers"]
        print(f"/cmd_vel 发布者    : {pubs if pubs else '无'}")
        if ros["lifecycle_states"]:
            lc_str = ", ".join(f"{k}={v}" for k, v in ros["lifecycle_states"].items())
            print(f"Nav2 生命周期节点  : {lc_str}")
        if ros["topic_freshness"]:
            print("关键数据流抽样     :")
            for topic, info in ros["topic_freshness"].items():
                print(
                    f"  • {topic}: discovered={info['discovered']}, frames={info['messages']}, "
                    f"basis={info['basis']}, age_s={info['age_s']}"
                )
    print("======================================================================")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="nav_ctl",
        description="四轮足导航统一启停、状态查询、托管录包与停录三栏自动验包工具",
    )
    parser.add_argument("--project-root", default=None, help="项目根目录（默认自动定位）")
    parser.add_argument("--state-dir", default=None, help="私有运行态目录（测试或自定义覆盖）")
    parser.add_argument("--json", action="store_true", help="以 JSON 输出结果")

    sub = parser.add_subparsers(dest="cmd", required=True)

    p_start = sub.add_parser("start", help="启动指定导航全栈并进行就绪门禁校验")
    p_start.add_argument("profile", choices=["height_obstacle", "height_jump", "2d"])
    p_start.add_argument("--livo", choices=["standard", "timing"], default="standard")
    p_start.add_argument("--dry-run", action="store_true")
    p_start.add_argument("--allow-unvalidated-2d", action="store_true")
    p_start.add_argument("--clear-fault", action="store_true")
    p_start.add_argument("--livo-wait", type=float, default=5.0)
    p_start.add_argument("--elevation-wait", type=float, default=5.0)
    p_start.add_argument("--readiness-timeout", type=float, default=25.0)

    p_stop = sub.add_parser("stop", help="一键安全停止全部受管导航栈（最高优先级，可重入）")
    p_stop.add_argument("--dry-run", action="store_true")
    p_stop.add_argument(
        "--adopt-legacy",
        action="store_true",
        help="显式认领并一并关闭外部旧脚本手工启动的同名会话/容器",
    )

    sub.add_parser("status", help="查看当前模式、生命周期、/cmd_vel 发布者、录包与磁盘余量")

    p_rec = sub.add_parser("record", help="托管录包开始或停止（停止后自动执行三栏体检）")
    rec_sub = p_rec.add_subparsers(dest="record_cmd", required=True)
    p_rec_start = rec_sub.add_parser("start", help="绑定当前运行模式开始受管录包")
    p_rec_start.add_argument("--profile", choices=["height_obstacle", "height_jump", "2d"], default=None)
    p_rec_start.add_argument("--tag", default=None, help="附加到包目录名的简短标签")
    p_rec_start.add_argument("--skip-preflight", action="store_true")

    p_rec_stop = rec_sub.add_parser("stop", help="优雅停止受管录包并立即输出三栏体检报告")
    p_rec_stop.add_argument("--timeout", type=float, default=15.0)

    p_ver = sub.add_parser("verify-bag", help="对指定 rosbag2 目录单独运行三栏体检")
    p_ver.add_argument("bag_dir", help="rosbag2 包目录路径")
    p_ver.add_argument("--save", action="store_true", help="将报告写入包目录内 bag_check_report.{json,txt}")

    # Internal detached helper invoked by `stop` when a bag was actively recording
    p_bg = sub.add_parser("_finalize-bag-bg")
    p_bg.add_argument("--session", required=True)
    p_bg.add_argument("--bag-dir", default="")

    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    project_root = Path(args.project_root).resolve() if args.project_root else _default_project_root()
    store = StateStore(args.state_dir)

    try:
        if args.cmd == "start":
            mgr = StackManager(project_root, store)
            res = mgr.start(
                args.profile,
                livo_mode=args.livo,
                dry_run=args.dry_run,
                allow_unvalidated_2d=args.allow_unvalidated_2d,
                clear_fault=args.clear_fault,
                livo_wait_s=args.livo_wait,
                elevation_wait_s=args.elevation_wait,
                readiness_timeout_s=args.readiness_timeout,
            )
            if args.json:
                print(json.dumps(res.__dict__, default=lambda o: o.__dict__, ensure_ascii=False, indent=2))
            else:
                tag = "OK" if res.ok else "ERROR"
                print(f"[{tag}] ({res.code}) {res.message}")
                for line in res.details:
                    print(f"  - {line}")
            return 0 if res.ok else 1

        if args.cmd == "stop":
            mgr = StackManager(project_root, store)
            res = mgr.stop(dry_run=args.dry_run, adopt_legacy=args.adopt_legacy)
            if args.json:
                print(json.dumps(res.__dict__, default=lambda o: o.__dict__, ensure_ascii=False, indent=2))
            else:
                tag = "OK" if res.ok else "WARN/FAULT"
                print(f"[{tag}] ({res.code}) {res.message}")
                for line in res.details:
                    print(f"  - {line}")
            return 0 if res.ok else 1

        if args.cmd == "status":
            mgr = StackManager(project_root, store)
            data = mgr.status()
            if args.json:
                print(json.dumps(data, ensure_ascii=False, indent=2))
            else:
                _print_status_human(data)
            return 0

        if args.cmd == "record":
            rec_mgr = BagRecorderManager(project_root, store)
            if args.record_cmd == "start":
                res = rec_mgr.start_recording(
                    profile_override=args.profile,
                    tag=args.tag,
                    skip_live_preflight=args.skip_preflight,
                )
            else:
                res = rec_mgr.stop_recording(flush_timeout_s=args.timeout)

            if args.json:
                out = {
                    "ok": res.ok,
                    "code": res.code,
                    "message": res.message,
                    "bag_dir": res.bag_dir,
                    "verification": res.verification.to_dict() if res.verification else None,
                }
                print(json.dumps(out, ensure_ascii=False, indent=2))
            else:
                tag = "OK" if res.ok else "ATTENTION"
                print(f"[{tag}] ({res.code}) {res.message}")
                for line in res.details:
                    print(line)
            return 0 if res.ok else 1

        if args.cmd == "verify-bag":
            verifier = BagVerifier()
            bag_path = Path(args.bag_dir).resolve()
            report = verifier.verify(bag_path)
            text = format_report_text(report)
            if args.save and bag_path.is_dir():
                (bag_path / "bag_check_report.json").write_text(
                    json.dumps(report.to_dict(), indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
                (bag_path / "bag_check_report.txt").write_text(text + "\n", encoding="utf-8")
            if args.json:
                print(json.dumps(report.to_dict(), ensure_ascii=False, indent=2))
            else:
                print(text)
            failed = (
                report.file_integrity.verdict == "FAIL"
                or report.data_analyzability.verdict == "FAIL"
                or report.anomaly_scan.verdict == "FAIL"
            )
            return 1 if failed else 0

        if args.cmd == "_finalize-bag-bg":
            rec_mgr = BagRecorderManager(project_root, store)
            clean = rec_mgr._wait_for_recorder_exit(args.session, timeout_s=15.0)
            res = rec_mgr.finalize_and_verify_bag(
                Path(args.bag_dir) if args.bag_dir else None, clean_stop=clean
            )
            for line in res.details:
                print(line)
            return 0 if res.ok else 1

    except LockBusyError as exc:
        if args.json:
            print(json.dumps({"ok": False, "code": "LOCK_BUSY", "message": str(exc)}, ensure_ascii=False))
        else:
            print(f"[BUSY] {exc}", file=sys.stderr)
        return 2

    return 0


if __name__ == "__main__":
    sys.exit(main())
