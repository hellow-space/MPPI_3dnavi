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
from .system_adapters import CommandRunner, DockerAdapter

# Unified exit codes across CLI, desktop wrapper, and standalone verify_bag.py:
#   0 -> Operation succeeded (or bag verification has zero FAIL columns and clean stop)
#   1 -> Operation rejected/faulted, incomplete stop, or at least one bag verification column is FAIL
#   2 -> Transition lock busy or CLI argument usage error
EXIT_OK = 0
EXIT_FAILURE = 1
EXIT_BUSY_OR_USAGE = 2


def _default_project_root() -> Path:
    env_root = os.environ.get("MPPI_PROJECT_ROOT")
    if env_root:
        return Path(env_root).resolve()
    return Path(__file__).resolve().parents[2]


def _print_status_human(data: dict) -> None:
    st = data["persisted_state"]
    rec = data.get("recorder_lease") or {}
    live = data["live"]
    ros = data["ros"]
    print("======================================================================")
    print(f"MPPI 导航与录包状态总览  ({utc_now_iso()})")
    print("----------------------------------------------------------------------")
    print(
        f"受管阶段: {st['phase']} (gen={st.get('generation', 0)})  |  模式: {st['profile'] or '无'}  |  定位后端: {st['livo_mode']}"
        + (f" ({st['livo_build_id']})" if st.get("livo_build_id") else "")
    )
    if st.get("fault_reason"):
        print(f"故障锁存: {st['fault_reason']}")
    print(
        f"ROS 域: ROS_DOMAIN_ID={ros['ros_domain_id']}"
        + ("（仅本机）" if ros.get("ros_localhost_only") == "1" else "")
        + f"  |  RMW={ros['rmw_implementation']}  |  剩余磁盘: {live['disk_free_gb']:.2f} GB"
    )
    print("----------------------------------------------------------------------")
    if live.get("tmux_probe_state") == "error":
        print(f"tmux 探针异常      : {live.get('tmux_probe_error')}")
    if live.get("docker_probe_state") == "error":
        print(f"Docker 探针异常    : {live.get('docker_probe_error')}")
    print(f"活跃导航 tmux 会话 : {live['nav_tmux_sessions'] or '无'}")
    print(f"活跃定位 tmux 会话 : {live['livo_tmux_sessions'] or '无'}")
    print(f"高程图容器运行中   : {'是 (elevation_env)' if live['elevation_container_running'] else '否'}")
    rec_desc = "否"
    if live["recorder_tmux_running"]:
        bag_target = rec.get("bag_dir") or "外部未认领"
        rec_id_short = (rec.get("recorder_id") or "unclaimed")[:8]
        rec_desc = f"是 (mppi_bag_record [id={rec_id_short}] -> {bag_target})"
    print(f"受管录包运行中     : {rec_desc}")
    if live["unclaimed_resources"]:
        print(
            f"非本工具认领资源   : {live['unclaimed_resources']} (stop --adopt-legacy 可显式接管关闭)"
        )
    print("----------------------------------------------------------------------")
    if not ros["probe_ok"]:
        print(f"ROS 图探针: 异常 ({ros['error']})")
    else:
        pubs = ros["cmd_vel_publishers"]
        if not pubs:
            print("/cmd_vel 发布端点  : 无")
        else:
            pub_items = [
                f"{p['node']}[gid={(p.get('gid') or '?')[:8]},PID={p.get('local_pids') or '未核实'}]"
                for p in pubs
            ]
            print(f"/cmd_vel 发布端点  : {', '.join(pub_items)}")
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
    p_start.add_argument("--readiness-timeout", type=float, default=60.0)

    p_stop = sub.add_parser("stop", help="一键安全停止全部受管导航栈（最高优先级，可重入）")
    p_stop.add_argument("--dry-run", action="store_true")
    p_stop.add_argument(
        "--adopt-legacy",
        action="store_true",
        help="显式认领并一并关闭外部旧脚本手工启动的同名会话/容器",
    )

    sub.add_parser("status", help="查看当前模式、生命周期、/cmd_vel 发布端点、录包与磁盘余量")

    p_rec = sub.add_parser("record", help="托管录包开始或停止（停止后自动执行三栏体检）")
    rec_sub = p_rec.add_subparsers(dest="record_cmd", required=True)
    p_rec_start = rec_sub.add_parser("start", help="绑定当前运行模式开始受管录包")
    p_rec_start.add_argument(
        "--profile", choices=["height_obstacle", "height_jump", "2d"], default=None
    )
    p_rec_start.add_argument("--tag", default=None, help="附加到包目录名的简短标签")
    p_rec_start.add_argument("--skip-preflight", action="store_true")

    p_rec_stop = rec_sub.add_parser("stop", help="优雅停止受管录包并立即输出三栏体检报告")
    p_rec_stop.add_argument("--timeout", type=float, default=15.0)
    p_rec_stop.add_argument(
        "--adopt-legacy",
        action="store_true",
        help="显式接管并停止外部同名录包会话",
    )

    p_ver = sub.add_parser("verify-bag", help="对指定 rosbag2 目录单独运行三栏体检")
    p_ver.add_argument("bag_dir", help="rosbag2 包目录路径")
    p_ver.add_argument(
        "--save", action="store_true", help="将报告写入包目录内 bag_check_report.{json,txt}"
    )

    # Internal detached helper invoked by `stop` when a bag was actively recording
    p_bg = sub.add_parser("_finalize-bag-bg")
    p_bg.add_argument("--recorder-id", required=True)
    p_bg.add_argument("--session", required=True)
    p_bg.add_argument("--session-token", default="")
    p_bg.add_argument("--bag-dir", default="")
    p_bg.add_argument("--send-sigint", action="store_true")

    # Internal legacy arbitration entrypoint used by scripts/navigation.sh
    p_nav_only = sub.add_parser("_nav-session")
    p_nav_only.add_argument("action", choices=["start", "stop"])
    p_nav_only.add_argument("mode", choices=["2d", "draw"])
    p_nav_only.add_argument("--custom-params", default=None)
    p_nav_only.add_argument("--allow-unvalidated-2d", action="store_true")
    p_nav_only.add_argument("--adopt-legacy", action="store_true")

    # Internal atomic Docker Engine API 204-vs-304 helper used by timing stack script
    p_doc = sub.add_parser("_docker-start-exclusive")
    p_doc.add_argument("container")
    p_doc.add_argument("--socket", default=None)

    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    project_root = (
        Path(args.project_root).resolve() if args.project_root else _default_project_root()
    )
    store = StateStore(args.state_dir)

    try:
        if args.cmd == "start":
            mgr = StackManager(project_root, store)
            live_cb = (lambda m: print(m, flush=True)) if not args.json else None
            res = mgr.start(
                args.profile,
                livo_mode=args.livo,
                dry_run=args.dry_run,
                allow_unvalidated_2d=args.allow_unvalidated_2d,
                clear_fault=args.clear_fault,
                livo_wait_s=args.livo_wait,
                elevation_wait_s=args.elevation_wait,
                readiness_timeout_s=args.readiness_timeout,
                progress_cb=live_cb,
            )
            if args.json:
                print(
                    json.dumps(
                        res.__dict__, default=lambda o: o.__dict__, ensure_ascii=False, indent=2
                    )
                )
            else:
                tag = "OK" if res.ok else "ERROR"
                print(f"[{tag}] ({res.code}) {res.message}")
                for line in res.details:
                    print(f"  - {line}")
            return EXIT_OK if res.ok else EXIT_FAILURE

        if args.cmd == "stop":
            mgr = StackManager(project_root, store)
            live_cb = (lambda m: print(m, flush=True)) if not args.json else None
            res = mgr.stop(
                dry_run=args.dry_run,
                adopt_legacy=args.adopt_legacy,
                progress_cb=live_cb,
            )
            if args.json:
                print(
                    json.dumps(
                        res.__dict__, default=lambda o: o.__dict__, ensure_ascii=False, indent=2
                    )
                )
            else:
                tag = "OK" if res.ok else "WARN/FAULT"
                print(f"[{tag}] ({res.code}) {res.message}")
                for line in res.details:
                    print(f"  - {line}")
            return EXIT_OK if res.ok else EXIT_FAILURE

        if args.cmd == "status":
            mgr = StackManager(project_root, store)
            data = mgr.status()
            if args.json:
                print(json.dumps(data, ensure_ascii=False, indent=2))
            else:
                _print_status_human(data)
            return EXIT_OK

        if args.cmd == "record":
            rec_mgr = BagRecorderManager(project_root, store)
            if args.record_cmd == "start":
                res = rec_mgr.start_recording(
                    profile_override=args.profile,
                    tag=args.tag,
                    skip_live_preflight=args.skip_preflight,
                )
            else:
                res = rec_mgr.stop_recording(
                    adopt_legacy=args.adopt_legacy,
                    flush_timeout_s=args.timeout,
                )

            if args.json:
                out = {
                    "ok": res.ok,
                    "code": res.code,
                    "message": res.message,
                    "bag_dir": res.bag_dir,
                    "recorder_id": res.recorder_id,
                    "verification": res.verification.to_dict() if res.verification else None,
                }
                print(json.dumps(out, ensure_ascii=False, indent=2))
            else:
                tag = "OK" if res.ok else "ATTENTION"
                print(f"[{tag}] ({res.code}) {res.message}")
                for line in res.details:
                    print(line)
            return EXIT_OK if res.ok else EXIT_FAILURE

        if args.cmd == "verify-bag":
            verifier = BagVerifier()
            bag_path = Path(args.bag_dir).resolve()
            report = verifier.verify(bag_path)
            text = format_report_text(report)
            if args.save and bag_path.is_dir():
                try:
                    (bag_path / "bag_check_report.json").write_text(
                        json.dumps(report.to_dict(), indent=2, ensure_ascii=False) + "\n",
                        encoding="utf-8",
                    )
                    (bag_path / "bag_check_report.txt").write_text(
                        text + "\n", encoding="utf-8"
                    )
                except OSError as exc:
                    print(f"[WARN] 保存验包报告文件失败：{exc}", file=sys.stderr)
            if args.json:
                print(json.dumps(report.to_dict(), ensure_ascii=False, indent=2))
            else:
                print(text)
            return EXIT_FAILURE if report.has_failure() else EXIT_OK

        if args.cmd == "_finalize-bag-bg":
            rec_mgr = BagRecorderManager(project_root, store)
            res = rec_mgr.run_detached_finalize(
                expected_recorder_id=args.recorder_id,
                session=args.session,
                session_token=args.session_token,
                bag_dir=Path(args.bag_dir) if args.bag_dir else None,
                send_sigint=args.send_sigint,
                flush_timeout_s=15.0,
            )
            for line in res.details:
                print(line)
            return EXIT_OK if res.ok else EXIT_FAILURE

        if args.cmd == "_nav-session":
            mgr = StackManager(project_root, store)
            if args.action == "start":
                res = mgr.start_nav_session_only(
                    args.mode,
                    custom_params=args.custom_params,
                    allow_unvalidated_2d=args.allow_unvalidated_2d,
                )
            else:
                res = mgr.stop_nav_session_only(args.mode, adopt_legacy=args.adopt_legacy)
            tag = "OK" if res.ok else "ERROR"
            print(f"[{tag}] ({res.code}) {res.message}")
            for line in res.details:
                print(f"  - {line}")
            return EXIT_OK if res.ok else EXIT_FAILURE

        if args.cmd == "_docker-start-exclusive":
            adapter = DockerAdapter(CommandRunner(), socket_path=args.socket)
            ok, tok, detail = adapter.start_container_exclusive(args.container)
            if tok and (ok or tok.startswith("PENDING_VERIFY:")):
                print(f"MPPI_CREATED_ELEV_TOKEN={tok}")
            if ok and tok:
                return EXIT_OK
            print(f"[ERROR] {detail}", file=sys.stderr)
            return EXIT_FAILURE

    except LockBusyError as exc:
        if args.json:
            print(
                json.dumps(
                    {"ok": False, "code": "LOCK_BUSY", "message": str(exc)}, ensure_ascii=False
                )
            )
        else:
            print(f"[BUSY] {exc}", file=sys.stderr)
        return EXIT_BUSY_OR_USAGE

    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
