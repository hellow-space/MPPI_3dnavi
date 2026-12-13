"""Three-column post-recording rosbag2 inspector (File Integrity / Data Analyzability / Anomalies)."""

from __future__ import annotations

from bisect import bisect_left
from collections import defaultdict, deque
import json
from math import isfinite
from pathlib import Path
import sqlite3
import subprocess
import sys
from typing import Any, Dict, List, Optional, Set, Tuple

import yaml

from .models import BagVerificationReport, ColumnReport
from .state_lock import utc_now_iso
from .system_adapters import disk_free_gb

# Fixed per-profile required stream contracts:
# - continuous: (topic, min_hz, max_allowed_gap_s)
# - latched: (topic, missing_verdict)
# - active_nav: topics expected when active navigation motion/planning occurs
PROFILE_STREAM_CONTRACTS: Dict[str, Dict[str, Any]] = {
    "height_obstacle": {
        "continuous": (
            ("/aft_mapped_to_init", 5.0, 1.0),
            ("/tf", 5.0, 1.0),
            ("/cmd_vel", 8.0, 1.0),
            ("/cloud_registered", 4.0, 1.2),
            ("/elevation_mapping_node/elevation_map", 4.0, 1.0),
            ("/height_obstacle_layer/height_difference_map", 2.0, 1.5),
            ("/local_costmap/costmap", 1.5, 2.5),
            ("/global_costmap/costmap", 0.3, 5.0),
        ),
        "latched": (
            ("/tf_static", "FAIL"),
            ("/map", "WARN"),
        ),
        "active_nav": (
            "/command/cmd_twist",
            "/command/cmd_twist_smoothed",
            "/plan",
        ),
    },
    "height_jump": {
        "continuous": (
            ("/aft_mapped_to_init", 5.0, 1.0),
            ("/tf", 5.0, 1.0),
            ("/cmd_vel", 8.0, 1.0),
            ("/cloud_registered", 4.0, 1.2),
            ("/elevation_mapping_node/elevation_map", 4.0, 1.0),
            ("/local_costmap/costmap", 1.5, 2.5),
            ("/global_costmap/costmap", 0.3, 5.0),
        ),
        "latched": (
            ("/tf_static", "FAIL"),
            ("/map", "WARN"),
        ),
        "active_nav": (
            "/command/cmd_twist",
            "/command/cmd_twist_smoothed",
            "/plan",
        ),
    },
    "2d": {
        "continuous": (
            ("/aft_mapped_to_init", 5.0, 1.0),
            ("/tf", 5.0, 1.0),
            ("/cmd_vel", 8.0, 1.0),
            ("/local_costmap/costmap", 1.5, 2.5),
            ("/global_costmap/costmap", 0.3, 5.0),
        ),
        "latched": (
            ("/tf_static", "FAIL"),
            ("/map", "FAIL"),
        ),
        "active_nav": (
            "/command/cmd_twist",
            "/command/cmd_twist_smoothed",
            "/plan",
        ),
    },
}


def _run_sqlite_quick_check(db_path: Path, timeout_s: float = 5.0) -> Tuple[str, str]:
    """Run SQLite PRAGMA quick_check in a child process with strict timeout."""
    code = (
        "import sqlite3, sys\n"
        "conn = sqlite3.connect(f'file:{sys.argv[1]}?mode=ro', uri=True)\n"
        "rows = conn.execute('PRAGMA quick_check;').fetchall()\n"
        "conn.close()\n"
        "ok = (len(rows) == 1 and rows[0][0] == 'ok')\n"
        "print('ok' if ok else ';'.join(str(r[0]) for r in rows))\n"
        "sys.exit(0 if ok else 2)\n"
    )
    try:
        res = subprocess.run(
            [sys.executable, "-c", code, str(db_path)],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
            close_fds=True,
        )
    except subprocess.TimeoutExpired:
        return "TIMEOUT", f"{db_path.name}: SQLite quick_check 超时(>{timeout_s:.1f}s)"
    if res.returncode == 0:
        return "OK", f"{db_path.name}: SQLite quick_check 通过"
    detail = (res.stdout or res.stderr).strip()
    return "FAIL", f"{db_path.name}: SQLite 校验异常 ({detail})"


def _summarize_manifest(manifest: Dict[str, Any]) -> Dict[str, Any]:
    if not manifest:
        return {"manifest_present": False}
    params_raw = str(manifest.get("params_file") or "")
    return {
        "manifest_present": True,
        "recorder_id": manifest.get("recorder_id"),
        "profile": manifest.get("profile"),
        "params_file": params_raw,
        "params_basename": Path(params_raw).name if params_raw else None,
        "livo_mode": manifest.get("livo_mode"),
        "livo_build_id": manifest.get("livo_build_id"),
        "git_sha": manifest.get("git_sha"),
        "git_dirty": manifest.get("git_dirty"),
        "ros_domain_id": manifest.get("ros_domain_id"),
        "rmw_implementation": manifest.get("rmw_implementation"),
        "clean_stop": manifest.get("clean_stop"),
    }


class BagVerifier:
    """Evaluates a recorded rosbag2 directory across 3 independent diagnostic dimensions."""

    def __init__(self, sqlite_check_timeout_s: float = 5.0) -> None:
        self.sqlite_check_timeout_s = sqlite_check_timeout_s

    def verify(self, bag_dir: str | Path) -> BagVerificationReport:
        bag_path = Path(bag_dir).resolve()
        manifest = self._load_manifest(bag_path)
        manifest_summary = _summarize_manifest(manifest)

        # 1. File integrity + raw SQLite index extraction
        file_col, db_files, _meta_info = self._check_file_integrity(bag_path, manifest)

        if file_col.verdict == "FAIL" and not db_files:
            empty_data = ColumnReport(
                verdict="FAIL",
                summary="因存储分片缺失或无法读取，无法进行话题覆盖度分析。",
            )
            empty_anom = ColumnReport(
                verdict="INDETERMINATE",
                summary="因包文件不完整，无法执行反序列化异常扫描（状态不可判定）。",
            )
            return BagVerificationReport(
                bag_dir=str(bag_path),
                checked_at=utc_now_iso(),
                profile=str(manifest.get("profile") or "unknown"),
                activity_mode="unknown",
                manifest_summary=manifest_summary,
                file_integrity=file_col,
                data_analyzability=empty_data,
                anomaly_scan=empty_anom,
            )

        topic_meta, topic_timestamps, ts_read_errors = self._read_sqlite_timestamps(db_files)
        profile = self._infer_profile(manifest, set(topic_meta.keys()))

        # 2. Content deserialize scan (never swallows corrupt messages!)
        deser = self._scan_serialized_messages(db_files, topic_meta)
        if ts_read_errors:
            deser["sqlite_scan_errors"].extend(ts_read_errors)
        activity_mode = self._infer_activity_mode(topic_timestamps, deser)

        # 3. Data analyzability column (fixed per-profile stream contract)
        data_col = self._check_data_analyzability(
            profile=profile,
            activity_mode=activity_mode,
            topic_timestamps=topic_timestamps,
        )

        # 4. Anomaly column (windowed TF, decode failures, active-window gaps, honest GridMap source age)
        anom_col = self._check_anomalies(
            profile=profile,
            activity_mode=activity_mode,
            topic_meta=topic_meta,
            topic_timestamps=topic_timestamps,
            deser=deser,
            manifest=manifest,
        )

        return BagVerificationReport(
            bag_dir=str(bag_path),
            checked_at=utc_now_iso(),
            profile=profile,
            activity_mode=activity_mode,
            manifest_summary=manifest_summary,
            file_integrity=file_col,
            data_analyzability=data_col,
            anomaly_scan=anom_col,
        )

    def _load_manifest(self, bag_path: Path) -> Dict[str, Any]:
        for candidate in (
            bag_path / "run_manifest.json",
            bag_path.parent / f"{bag_path.name}.manifest.json",
        ):
            if candidate.is_file():
                try:
                    data = json.loads(candidate.read_text(encoding="utf-8"))
                    if isinstance(data, dict):
                        return data
                except Exception:
                    pass
        return {}

    def _check_file_integrity(
        self, bag_path: Path, manifest: Dict[str, Any]
    ) -> Tuple[ColumnReport, List[Path], Dict[str, Any]]:
        items: List[str] = []
        metrics: Dict[str, Any] = {}
        verdict = "PASS"

        def escalate(new_v: str) -> None:
            nonlocal verdict
            rank = {"PASS": 0, "WARN": 1, "INDETERMINATE": 2, "FAIL": 3}
            if rank[new_v] > rank[verdict]:
                verdict = new_v

        if not bag_path.is_dir():
            return (
                ColumnReport("FAIL", f"包目录不存在：{bag_path}"),
                [],
                {},
            )

        free_gb = round(disk_free_gb(bag_path), 2)
        metrics["disk_free_gb"] = free_gb
        if free_gb < 2.0:
            escalate("FAIL")
            items.append(f"目标盘剩余空间极低：{free_gb:.2f} GB (< 2.0 GB)")
        elif free_gb < 5.0:
            escalate("WARN")
            items.append(f"目标盘剩余空间偏低：{free_gb:.2f} GB (< 5.0 GB)")
        else:
            items.append(f"目标盘剩余空间：{free_gb:.2f} GB")

        stop_reason = manifest.get("stop_reason")
        if stop_reason == "exited_before_stop":
            escalate("WARN")
            items.append("停录标记：提前退出，停录方式未证实（进入停录时进程已不存在，非本次 SIGINT 优雅停录）")
        elif manifest.get("clean_stop") is False:
            escalate("FAIL")
            items.append("停录标记：不完整（recorder 超时未正常退出，metadata 或尾部数据可能缺失）")
        elif manifest.get("clean_stop") is True:
            items.append("停录标记：SIGINT 优雅退出落盘")

        meta_file = bag_path / "metadata.yaml"
        if not meta_file.is_file():
            return (
                ColumnReport(
                    "FAIL", "缺少 metadata.yaml（录包可能被强杀或尚未完成写盘）", items, metrics
                ),
                [],
                {},
            )

        try:
            raw_meta = yaml.safe_load(meta_file.read_text(encoding="utf-8")) or {}
            info = raw_meta.get("rosbag2_bagfile_information")
            if not isinstance(info, dict):
                raise ValueError("缺少 rosbag2_bagfile_information 节点")
        except Exception as exc:
            return (
                ColumnReport("FAIL", f"metadata.yaml 解析失败：{exc}", items, metrics),
                [],
                {},
            )

        rel_files = info.get("relative_file_paths") or []
        if not rel_files:
            return (
                ColumnReport("FAIL", "metadata.yaml 中未列出任何数据分片文件", items, metrics),
                [],
                info,
            )

        db_files: List[Path] = []
        total_bytes = 0
        for rel in rel_files:
            fp = bag_path / rel
            if not fp.is_file():
                escalate("FAIL")
                items.append(f"数据分片缺失：{rel}")
                continue
            sz = fp.stat().st_size
            total_bytes += sz
            if sz == 0:
                escalate("FAIL")
                items.append(f"数据分片为空文件 (0 B)：{rel}")
                continue
            if fp.suffix == ".db3":
                db_files.append(fp)
                qc_state, qc_msg = _run_sqlite_quick_check(
                    fp, timeout_s=self.sqlite_check_timeout_s
                )
                items.append(qc_msg)
                if qc_state == "FAIL":
                    escalate("FAIL")
                elif qc_state == "TIMEOUT":
                    escalate("WARN")

        metrics["total_size_mb"] = round(total_bytes / (1024.0 * 1024.0), 2)
        meta_count = int(info.get("message_count", 0))
        meta_dur_ns = int((info.get("duration") or {}).get("nanoseconds", 0))
        metrics["metadata_message_count"] = meta_count
        metrics["metadata_duration_s"] = round(meta_dur_ns / 1e9, 3)

        if db_files and verdict != "FAIL":
            sql_count = 0
            min_ts: Optional[int] = None
            max_ts: Optional[int] = None
            try:
                for dbf in db_files:
                    conn = sqlite3.connect(f"file:{dbf}?mode=ro", uri=True)
                    row = conn.execute(
                        "SELECT COUNT(*), MIN(timestamp), MAX(timestamp) FROM messages"
                    ).fetchone()
                    conn.close()
                    if row and row[0]:
                        sql_count += int(row[0])
                        if row[1] is not None:
                            min_ts = (
                                int(row[1]) if min_ts is None else min(min_ts, int(row[1]))
                            )
                        if row[2] is not None:
                            max_ts = (
                                int(row[2]) if max_ts is None else max(max_ts, int(row[2]))
                            )
                metrics["sqlite_message_count"] = sql_count
                sql_dur_s = (
                    ((max_ts - min_ts) / 1e9)
                    if (min_ts is not None and max_ts is not None)
                    else 0.0
                )
                metrics["sqlite_duration_s"] = round(sql_dur_s, 3)

                if sql_count == 0:
                    escalate("FAIL")
                    items.append("包内总消息数为 0 帧")
                elif sql_count != meta_count:
                    escalate("WARN")
                    items.append(f"消息计数不一致：metadata={meta_count} vs sqlite={sql_count}")
                else:
                    items.append(
                        f"分片与计数一致：共 {sql_count} 帧，时长 {sql_dur_s:.2f} s，大小 {metrics['total_size_mb']:.2f} MB"
                    )
            except sqlite3.Error as exc:
                escalate("FAIL")
                items.append(f"读取 SQLite 消息索引失败：{exc}")

        summary = {
            "PASS": "metadata 与全部分片完整可读，计数与时长一致。",
            "WARN": "文件可读，但存在计数偏差、磁盘低余量或 quick_check 超时告警。",
            "FAIL": "包文件不完整、损坏或 0 消息，不可作为可靠实验证据。",
            "INDETERMINATE": "包文件部分指标无法判定。",
        }[verdict]
        return ColumnReport(verdict, summary, items, metrics), db_files, info

    def _read_sqlite_timestamps(
        self, db_files: List[Path]
    ) -> Tuple[Dict[str, str], Dict[str, List[int]], List[str]]:
        topic_types: Dict[str, str] = {}
        timestamps: Dict[str, List[int]] = defaultdict(list)
        errors: List[str] = []
        for dbf in db_files:
            try:
                conn = sqlite3.connect(f"file:{dbf}?mode=ro", uri=True)
                id_to_name: Dict[int, str] = {}
                for tid, name, ttype in conn.execute("SELECT id, name, type FROM topics"):
                    id_to_name[int(tid)] = str(name)
                    topic_types[str(name)] = str(ttype)
                for tid, ts in conn.execute(
                    "SELECT topic_id, timestamp FROM messages ORDER BY timestamp ASC"
                ):
                    tname = id_to_name.get(int(tid))
                    if tname:
                        timestamps[tname].append(int(ts))
                conn.close()
            except sqlite3.Error as exc:
                errors.append(f"{dbf.name}: {exc}")
        for tname in timestamps:
            timestamps[tname].sort()
        return topic_types, dict(timestamps), errors

    def _infer_profile(self, manifest: Dict[str, Any], topics: Set[str]) -> str:
        if manifest.get("profile"):
            return str(manifest["profile"])
        if "/height_obstacle_layer/height_difference_map" in topics:
            return "height_obstacle"
        if "/elevation_mapping_node/elevation_map" in topics or "/cloud_registered" in topics:
            return "height_jump"
        return "2d"

    def _infer_activity_mode(
        self, timestamps: Dict[str, List[int]], deser: Dict[str, Any]
    ) -> str:
        # Note: real Nav2 controller_server/velocity_smoother emit a final all-zero Twist on deactivate;
        # therefore rely on planning/goal topics OR actual non-zero velocity frames (`nonzero_cmd_count > 0`).
        nav_triggers = (
            "/goal_pose",
            "/plan",
            "/trajectories",
        )
        if any(len(timestamps.get(t, ())) > 0 for t in nav_triggers):
            return "active_navigation"
        if deser.get("nonzero_cmd_count", 0) > 0:
            return "active_navigation"
        return "static_idle"

    def _check_data_analyzability(
        self,
        *,
        profile: str,
        activity_mode: str,
        topic_timestamps: Dict[str, List[int]],
    ) -> ColumnReport:
        items: List[str] = []
        metrics: Dict[str, Any] = {"topics": {}, "profile_contract": profile}
        verdict = "PASS"

        def escalate(new_v: str) -> None:
            nonlocal verdict
            rank = {"PASS": 0, "WARN": 1, "INDETERMINATE": 2, "FAIL": 3}
            if rank[new_v] > rank[verdict]:
                verdict = new_v

        all_ts = [ts for seq in topic_timestamps.values() for ts in seq]
        if not all_ts:
            return ColumnReport("FAIL", "包内无任何可读话题消息。")

        contract = PROFILE_STREAM_CONTRACTS.get(profile)
        if contract is None:
            return ColumnReport(
                "FAIL",
                f"未知导航模式 profile={profile}，无法匹配必录话题合同。",
            )

        bag_start_ns = min(all_ts)
        bag_end_ns = max(all_ts)
        bag_dur_s = max(0.0, (bag_end_ns - bag_start_ns) / 1e9)
        metrics["bag_duration_s"] = round(bag_dur_s, 3)
        items.append(
            f"绑定合同：profile={profile}，状态={'实际导航态' if activity_mode == 'active_navigation' else '静态/待机态'}，总跨度 {bag_dur_s:.2f}s"
        )

        for topic, min_hz, max_gap_limit in contract["continuous"]:
            seq = topic_timestamps.get(topic, [])
            cnt = len(seq)
            if cnt == 0:
                escalate("FAIL")
                items.append(f"[缺失 0 帧] {topic}（{profile} 模式必录连续流）")
                metrics["topics"][topic] = {"count": 0}
                continue

            span_s = (seq[-1] - seq[0]) / 1e9 if cnt > 1 else 0.0
            hz = ((cnt - 1) / span_s) if span_s > 0.05 else float(cnt)
            cov = (span_s / bag_dur_s) if bag_dur_s >= 2.0 else 1.0
            gaps = [(seq[i] - seq[i - 1]) / 1e9 for i in range(1, cnt)]
            lead_gap = (seq[0] - bag_start_ns) / 1e9
            tail_gap = (bag_end_ns - seq[-1]) / 1e9
            max_gap = (
                max(gaps + [lead_gap, tail_gap])
                if bag_dur_s >= 1.5
                else (max(gaps) if gaps else 0.0)
            )

            metrics["topics"][topic] = {
                "count": cnt,
                "hz": round(hz, 2),
                "coverage": round(cov, 3),
                "max_gap_s": round(max_gap, 3),
            }

            if bag_dur_s >= 3.0 and hz < min_hz:
                escalate("WARN")
                items.append(
                    f"[低频告警] {topic}: {cnt} 帧, {hz:.1f} Hz (< {min_hz} Hz), 最大断档 {max_gap:.2f}s"
                )
            elif bag_dur_s >= 3.0 and max_gap > max_gap_limit:
                escalate("WARN")
                items.append(
                    f"[断档告警] {topic}: {cnt} 帧, {hz:.1f} Hz, 最大空档 {max_gap:.2f}s (> {max_gap_limit}s)"
                )
            else:
                items.append(
                    f"[正常] {topic}: {cnt} 帧, {hz:.1f} Hz, 覆盖 {cov*100:.0f}%, 最大空档 {max_gap:.2f}s"
                )

        # Static / latched topics: NO frequency floor!
        for latched, missing_verdict in contract["latched"]:
            cnt = len(topic_timestamps.get(latched, []))
            metrics["topics"][latched] = {"count": cnt}
            if cnt == 0:
                escalate(missing_verdict)
                items.append(f"[缺失 0 帧] {latched}（静态锁存话题需至少 1 帧，不设频率下限）")
            else:
                items.append(f"[正常] {latched}: {cnt} 帧（静态锁存话题，不设频率下限）")

        # Navigation-only streams: checked in active_navigation, never false-alarmed in static_idle!
        nav_streams = contract["active_nav"]
        if activity_mode == "active_navigation":
            for topic in nav_streams:
                cnt = len(topic_timestamps.get(topic, []))
                metrics["topics"][topic] = {"count": cnt}
                if cnt == 0:
                    escalate("WARN")
                    items.append(f"[导航态缺帧] {topic}: 0 帧（检测到导航活动但未录到该话题）")
                else:
                    items.append(f"[导航态已捕获] {topic}: {cnt} 帧")
        else:
            items.append(
                "待机/静态包：未触发导航运动，不将 "
                + " / ".join(nav_streams)
                + " 的 0 帧判为异常。"
            )

        summary = {
            "PASS": f"{profile} 合同必录话题齐全、时间覆盖与频率正常，可直接用于离线回放与诊断。",
            "WARN": "核心话题可分析，但存在频率偏低、局部断档或导航辅助流缺帧，分析时需留意。",
            "FAIL": f"缺少 {profile} 模式合同关键必录流（如定位、TF、高程/高差图或 /cmd_vel），无法支撑完整分析。",
            "INDETERMINATE": "部分话题可分析性无法判定。",
        }[verdict]
        return ColumnReport(verdict, summary, items, metrics)

    def _scan_serialized_messages(
        self, db_files: List[Path], topic_meta: Dict[str, str]
    ) -> Dict[str, Any]:
        """Deserialize key messages without ever swallowing decode errors or unknown types."""
        info: Dict[str, Any] = {
            "deserializer_available": False,
            "unknown_msg_types": {},
            "decode_failures": defaultdict(int),
            "sqlite_scan_errors": [],
            "tf_all_edges": set(),
            "static_tf_first_ns": {},
            "dynamic_tf_timestamps": defaultdict(list),
            "nan_inf_topics": set(),
            "nonzero_cmd_count": 0,
            "first_nonzero_cmd_ns": None,
            "last_nonzero_cmd_ns": None,
            "max_abs_vx": 0.0,
            "max_abs_wz": 0.0,
            "elev_msg_count": 0,
            "elev_stamped_count": 0,
            "elev_future_stamp_count": 0,
            "elev_ages_s": [],
            "cloud_msg_count": 0,
            "cloud_stamped_count": 0,
            "cloud_ages_s": [],
        }
        try:
            from rclpy.serialization import deserialize_message
            from rosidl_runtime_py.utilities import get_message
        except Exception as exc:
            info["deserializer_error"] = str(exc)
            return info

        info["deserializer_available"] = True
        target_topics = {
            "/tf",
            "/tf_static",
            "/cmd_vel",
            "/command/cmd_twist",
            "/command/cmd_twist_smoothed",
            "/elevation_mapping_node/elevation_map",
            "/cloud_registered",
        }
        msg_classes: Dict[str, Any] = {}
        for tname in target_topics:
            ttype = topic_meta.get(tname)
            if ttype:
                try:
                    msg_classes[tname] = get_message(ttype)
                except Exception as exc:
                    info["unknown_msg_types"][tname] = f"{ttype} ({exc})"

        vel_topics = ("/cmd_vel", "/command/cmd_twist", "/command/cmd_twist_smoothed")

        for dbf in db_files:
            try:
                conn = sqlite3.connect(f"file:{dbf}?mode=ro", uri=True)
                id_map: Dict[int, str] = {}
                for tid, name in conn.execute("SELECT id, name FROM topics"):
                    if str(name) in msg_classes:
                        id_map[int(tid)] = str(name)
                if not id_map:
                    conn.close()
                    continue
                placeholders = ",".join("?" for _ in id_map)
                query = (
                    f"SELECT topic_id, timestamp, data FROM messages "
                    f"WHERE topic_id IN ({placeholders}) ORDER BY timestamp ASC"
                )
                for tid, ts_ns, blob in conn.execute(query, tuple(id_map.keys())):
                    tname = id_map[int(tid)]
                    cls = msg_classes[tname]
                    ts_int = int(ts_ns)
                    try:
                        msg = deserialize_message(bytes(blob), cls)
                    except Exception:
                        info["decode_failures"][tname] += 1
                        continue

                    if tname == "/tf_static":
                        for tr in getattr(msg, "transforms", ()):
                            parent = (tr.header.frame_id or "").lstrip("/")
                            child = (tr.child_frame_id or "").lstrip("/")
                            if parent and child:
                                edge = (parent, child)
                                info["tf_all_edges"].add(edge)
                                prev = info["static_tf_first_ns"].get(edge)
                                info["static_tf_first_ns"][edge] = (
                                    ts_int if prev is None else min(prev, ts_int)
                                )

                    elif tname == "/tf":
                        for tr in getattr(msg, "transforms", ()):
                            parent = (tr.header.frame_id or "").lstrip("/")
                            child = (tr.child_frame_id or "").lstrip("/")
                            if parent and child:
                                edge = (parent, child)
                                info["tf_all_edges"].add(edge)
                                info["dynamic_tf_timestamps"][edge].append(ts_int)

                    elif tname in vel_topics:
                        vals = (
                            msg.linear.x,
                            msg.linear.y,
                            msg.linear.z,
                            msg.angular.x,
                            msg.angular.y,
                            msg.angular.z,
                        )
                        if not all(isfinite(v) for v in vals):
                            info["nan_inf_topics"].add(tname)
                        else:
                            vx = abs(float(msg.linear.x))
                            wz = abs(float(msg.angular.z))
                            info["max_abs_vx"] = max(info["max_abs_vx"], vx)
                            info["max_abs_wz"] = max(info["max_abs_wz"], wz)
                            if vx > 1e-3 or wz > 1e-3:
                                info["nonzero_cmd_count"] += 1
                                if info["first_nonzero_cmd_ns"] is None:
                                    info["first_nonzero_cmd_ns"] = ts_int
                                else:
                                    info["first_nonzero_cmd_ns"] = min(
                                        info["first_nonzero_cmd_ns"], ts_int
                                    )
                                if info["last_nonzero_cmd_ns"] is None:
                                    info["last_nonzero_cmd_ns"] = ts_int
                                else:
                                    info["last_nonzero_cmd_ns"] = max(
                                        info["last_nonzero_cmd_ns"], ts_int
                                    )

                    elif tname == "/elevation_mapping_node/elevation_map":
                        info["elev_msg_count"] += 1
                        hdr = getattr(msg, "header", None) or getattr(
                            getattr(msg, "info", None), "header", None
                        )
                        if hdr is not None:
                            st = hdr.stamp
                            st_ns = int(st.sec) * 1_000_000_000 + int(st.nanosec)
                            if st_ns > 0:
                                info["elev_stamped_count"] += 1
                                age_s = (ts_int - st_ns) / 1e9
                                if age_s < -0.10:
                                    info["elev_future_stamp_count"] += 1
                                info["elev_ages_s"].append(age_s)

                    elif tname == "/cloud_registered":
                        info["cloud_msg_count"] += 1
                        hdr = getattr(msg, "header", None)
                        if hdr is not None:
                            st = hdr.stamp
                            st_ns = int(st.sec) * 1_000_000_000 + int(st.nanosec)
                            if st_ns > 0:
                                info["cloud_stamped_count"] += 1
                                info["cloud_ages_s"].append((ts_int - st_ns) / 1e9)
                conn.close()
            except sqlite3.Error as exc:
                info["sqlite_scan_errors"].append(f"{dbf.name}: {exc}")

        for edge in info["dynamic_tf_timestamps"]:
            info["dynamic_tf_timestamps"][edge].sort()
        info["decode_failures"] = dict(info["decode_failures"])
        return info

    @staticmethod
    def _bfs_connected(edges: Set[Tuple[str, str]], src: str = "map", dst: str = "base_link") -> bool:
        if not edges:
            return False
        adj: Dict[str, Set[str]] = defaultdict(set)
        for u, v in edges:
            adj[u].add(v)
            adj[v].add(u)
        if src not in adj or dst not in adj:
            return False
        q = deque([src])
        seen = {src}
        while q:
            cur = q.popleft()
            if cur == dst:
                return True
            for nxt in adj[cur]:
                if nxt not in seen:
                    seen.add(nxt)
                    q.append(nxt)
        return False

    def _evaluate_windowed_tf(
        self,
        *,
        bag_start_ns: int,
        bag_end_ns: int,
        active_window: Optional[Tuple[int, int]],
        deser: Dict[str, Any],
    ) -> Dict[str, Any]:
        """Verify map <-> base_link reconstructability at concurrent 0.5s sample windows (max dynamic TF age 1.0s)."""
        topology_connected = self._bfs_connected(deser["tf_all_edges"])
        static_first: Dict[Tuple[str, str], int] = deser["static_tf_first_ns"]
        dyn_ts: Dict[Tuple[str, str], List[int]] = deser["dynamic_tf_timestamps"]

        dyn_max_age_ns = 1_000_000_000  # 1.0 s validity horizon for dynamic /tf
        dyn_ahead_ns = 250_000_000  # 0.25 s interpolation slack
        static_grace_ns = 500_000_000  # 0.5 s startup latch tolerance
        step_ns = 500_000_000  # 0.5 s sampling grid

        span_ns = max(0, bag_end_ns - bag_start_ns)
        if span_ns <= step_ns:
            sample_points = [bag_end_ns]
        else:
            start_eval = bag_start_ns + min(step_ns, span_ns // 4)
            sample_points = list(range(start_eval, bag_end_ns + 1, step_ns))
            if sample_points[-1] != bag_end_ns:
                sample_points.append(bag_end_ns)

        def _connected_at(t_ns: int) -> bool:
            active_edges: Set[Tuple[str, str]] = set()
            for edge, first_ns in static_first.items():
                if first_ns <= t_ns + static_grace_ns:
                    active_edges.add(edge)
            lo = t_ns - dyn_max_age_ns
            hi = t_ns + dyn_ahead_ns
            for edge, ts_list in dyn_ts.items():
                idx = bisect_left(ts_list, lo)
                if idx < len(ts_list) and ts_list[idx] <= hi:
                    active_edges.add(edge)
            return self._bfs_connected(active_edges)

        valid_count = sum(1 for t_ns in sample_points if _connected_at(t_ns))
        total_count = len(sample_points)
        ratio = (valid_count / total_count) if total_count > 0 else 0.0

        active_win_ok = True
        if active_window is not None:
            a0, a1 = active_window
            if a1 >= a0:
                act_pts = list(range(a0, a1 + 1, step_ns))
                if not act_pts or act_pts[-1] != a1:
                    act_pts.append(a1)
                active_win_ok = all(_connected_at(t_ns) for t_ns in act_pts)

        return {
            "topology_ever_connected": topology_connected,
            "window_total": total_count,
            "window_valid": valid_count,
            "window_coverage_ratio": round(ratio, 3),
            "active_window_all_connected": active_win_ok,
        }

    def _check_anomalies(
        self,
        *,
        profile: str,
        activity_mode: str,
        topic_meta: Dict[str, str],
        topic_timestamps: Dict[str, List[int]],
        deser: Dict[str, Any],
        manifest: Dict[str, Any],
    ) -> ColumnReport:
        items: List[str] = []
        metrics: Dict[str, Any] = {}
        verdict = "PASS"

        def escalate(new_v: str) -> None:
            nonlocal verdict
            rank = {"PASS": 0, "WARN": 1, "INDETERMINATE": 2, "FAIL": 3}
            if rank[new_v] > rank[verdict]:
                verdict = new_v

        if not deser.get("deserializer_available"):
            return ColumnReport(
                "INDETERMINATE",
                f"当前 Python 环境缺少 ROS 反序列化支持 ({deser.get('deserializer_error')})，请在 source /opt/ros/humble/setup.bash 后重验。",
            )

        # 0. SQLite scan / CDR decode failures / unknown message types (NEVER swallowed!)
        if deser["sqlite_scan_errors"]:
            escalate("FAIL")
            items.append("SQLite 消息扫描异常：" + "; ".join(deser["sqlite_scan_errors"]))

        decode_failures: Dict[str, int] = deser["decode_failures"]
        metrics["decode_failures"] = decode_failures
        if decode_failures:
            escalate("FAIL")
            desc = ", ".join(f"{t}={n}帧" for t, n in sorted(decode_failures.items()))
            items.append(f"CDR 消息反序列化失败（数据损坏或类型不兼容）：{desc}")

        unknown_types: Dict[str, str] = deser["unknown_msg_types"]
        metrics["unknown_msg_types"] = unknown_types
        if unknown_types:
            escalate("INDETERMINATE")
            desc = ", ".join(f"{t}->{tp}" for t, tp in sorted(unknown_types.items()))
            items.append(f"当前环境缺少消息类型定义，对应信号异常扫描【不可判定】：{desc}")

        all_ts = [ts for seq in topic_timestamps.values() for ts in seq]
        bag_start_ns = min(all_ts) if all_ts else 0
        bag_end_ns = max(all_ts) if all_ts else 0

        t0_ns = deser.get("first_nonzero_cmd_ns")
        t1_ns = deser.get("last_nonzero_cmd_ns")
        active_win = (
            (int(t0_ns), int(t1_ns))
            if (
                activity_mode == "active_navigation"
                and t0_ns is not None
                and t1_ns is not None
                and t1_ns > t0_ns
            )
            else None
        )

        # 1. Time-windowed TF concurrent edge coverage: map -> ... -> base_link
        tf_eval = self._evaluate_windowed_tf(
            bag_start_ns=bag_start_ns,
            bag_end_ns=bag_end_ns,
            active_window=active_win,
            deser=deser,
        )
        metrics["tf_window_check"] = tf_eval
        metrics["tf_window_edge_coverage_ok"] = (
            tf_eval["window_valid"] == tf_eval["window_total"] and tf_eval["window_total"] > 0
        )

        if tf_eval["window_valid"] == 0:
            escalate("FAIL")
            if tf_eval["topology_ever_connected"]:
                items.append(
                    "TF 同时段边覆盖错时断裂：全包静态合并存在拓扑路径，但在同一 1.0s 时间窗内不存在同时段 map <-> base_link 连通边！"
                )
            else:
                items.append("TF 链断裂：/tf + /tf_static 缺少 map 到 base_link 连通边！")
        elif not tf_eval["active_window_all_connected"] or tf_eval["window_coverage_ratio"] < 0.85:
            escalate("FAIL")
            items.append(
                f"TF 同时段边覆盖断流：map <-> base_link 仅在 {tf_eval['window_valid']}/{tf_eval['window_total']} "
                f"({tf_eval['window_coverage_ratio']*100:.0f}%) 采样窗内同时段连通（活跃运动期存在断链）！"
            )
        elif tf_eval["window_coverage_ratio"] < 1.0:
            escalate("WARN")
            items.append(
                f"TF 同时段边覆盖首尾局部空档：map <-> base_link 在 {tf_eval['window_valid']}/{tf_eval['window_total']} "
                f"({tf_eval['window_coverage_ratio']*100:.0f}%) 采样窗内同时段连通（非活跃期边界）。"
            )
        else:
            items.append(
                f"TF 同时段边覆盖校验通过：map <-> base_link 在 {tf_eval['window_valid']}/{tf_eval['window_total']} (100%) "
                "采样窗内存在同时段连通边（注：此快检为边覆盖校验，未执行完整 tf2 数值插值查询）。"
            )

        # 2. NaN / Inf in velocity commands
        bad_vel = sorted(deser["nan_inf_topics"])
        metrics["nan_inf_velocity_topics"] = bad_vel
        metrics["max_abs_vx"] = round(float(deser["max_abs_vx"]), 3)
        metrics["max_abs_wz"] = round(float(deser["max_abs_wz"]), 3)
        if bad_vel:
            escalate("FAIL")
            items.append("速度指令异常：检测到 NaN/Inf 非有限数值于 " + ", ".join(bad_vel))
        else:
            items.append(
                f"速度指令数值正常：无 NaN/Inf（峰值 |vx|={metrics['max_abs_vx']:.2f} m/s, |wz|={metrics['max_abs_wz']:.2f} rad/s；注：零指令≠实车物理停稳）。"
            )

        # 3. Stream dropout during active motion window (including /cmd_vel and /command/cmd_twist_smoothed!)
        if active_win is not None and (active_win[1] - active_win[0]) >= 500_000_000:
            a0_ns, a1_ns = active_win
            metrics["active_motion_span_s"] = round((a1_ns - a0_ns) / 1e9, 3)

            # 3a. Command streams (/cmd_vel & /command/cmd_twist_smoothed)
            cmd_seq = [ts for ts in topic_timestamps.get("/cmd_vel", []) if a0_ns <= ts <= a1_ns]
            if not cmd_seq:
                escalate("FAIL")
                items.append("活跃运动期控制断链：/cmd_vel 在有速度输出区间内为 0 帧！")
            else:
                pts = [a0_ns] + cmd_seq + [a1_ns]
                cmd_gap = max((pts[i] - pts[i - 1]) / 1e9 for i in range(1, len(pts)))
                metrics["active_cmd_vel_max_gap_s"] = round(cmd_gap, 3)
                if cmd_gap > 1.0:
                    escalate("FAIL")
                    items.append(f"活跃运动期控制严重断流：/cmd_vel 最大空档 {cmd_gap:.2f}s (> 1.0s)！")
                elif cmd_gap > 0.5:
                    escalate("WARN")
                    items.append(f"活跃运动期控制断档告警：/cmd_vel 最大空档 {cmd_gap:.2f}s (> 0.5s)！")

            if "/command/cmd_twist_smoothed" not in topic_meta:
                escalate("INDETERMINATE")
                items.append(
                    "活跃运动期平滑速度流缺失：包内未录制 /command/cmd_twist_smoothed，控制链路与 keep_zero 掩盖关系【不可判定】。"
                )
            else:
                sm_seq = [
                    ts
                    for ts in topic_timestamps.get("/command/cmd_twist_smoothed", [])
                    if a0_ns <= ts <= a1_ns
                ]
                if not sm_seq:
                    escalate("WARN")
                    items.append(
                        "活跃运动期平滑流为 0 帧：/command/cmd_twist_smoothed 在运动窗口内无消息（运动可能非控制器驱动）。"
                    )
                else:
                    pts_sm = [a0_ns] + sm_seq + [a1_ns]
                    sm_gap = max(
                        (pts_sm[i] - pts_sm[i - 1]) / 1e9 for i in range(1, len(pts_sm))
                    )
                    metrics["active_cmd_smoothed_max_gap_s"] = round(sm_gap, 3)
                    if sm_gap > 1.0:
                        escalate("FAIL")
                        items.append(
                            f"活跃运动期平滑速度流严重断链：/command/cmd_twist_smoothed 最大空档 {sm_gap:.2f}s (> 1.0s)！"
                        )
                    elif sm_gap > 0.5:
                        escalate("WARN")
                        items.append(
                            f"活跃运动期平滑速度流断档：/command/cmd_twist_smoothed 最大空档 {sm_gap:.2f}s (> 0.5s)！"
                        )

            # 3b. Localization, TF, and 2.5D perception streams
            watch = ["/aft_mapped_to_init", "/tf"]
            if profile in ("height_obstacle", "height_jump"):
                watch.extend(["/cloud_registered", "/elevation_mapping_node/elevation_map"])
            for topic in watch:
                seq = topic_timestamps.get(topic, [])
                in_win = [ts for ts in seq if a0_ns <= ts <= a1_ns]
                if not in_win:
                    escalate("FAIL")
                    items.append(f"活跃运动期感知/定位断链：{topic} 在有速度输出期间为 0 帧！")
                    continue
                pts = [a0_ns] + in_win + [a1_ns]
                max_win_gap = max((pts[i] - pts[i - 1]) / 1e9 for i in range(1, len(pts)))
                if max_win_gap > 2.0:
                    escalate("FAIL")
                    items.append(
                        f"活跃运动期严重断流：{topic} 在运动期间出现 {max_win_gap:.2f}s (> 2.0s) 中断！"
                    )
                elif max_win_gap > 1.0:
                    escalate("WARN")
                    items.append(
                        f"活跃运动期空档：{topic} 在运动期间出现 {max_win_gap:.2f}s (> 1.0s) 断流！"
                    )

        # 4. Honest 2.5D Elevation header stamp vs true pointcloud-fusion source age
        if profile in ("height_obstacle", "height_jump"):
            elev_cnt = deser["elev_msg_count"]
            stamped_cnt = deser["elev_stamped_count"]
            if elev_cnt == 0:
                escalate("FAIL")
                items.append("高程图缺失：0 帧 /elevation_mapping_node/elevation_map。")
            elif stamped_cnt == 0:
                escalate("INDETERMINATE")
                items.append("GridMap 消息头时间戳缺失（header.stamp 全为 0）：消息头与源观测年龄均【不可判定】。")
            else:
                ages = sorted(deser["elev_ages_s"])
                p95 = ages[min(len(ages) - 1, int(0.95 * len(ages)))]
                max_age = ages[-1]
                metrics["gridmap_header_age_p95_s"] = round(p95, 3)
                metrics["gridmap_header_age_max_s"] = round(max_age, 3)
                if deser["elev_future_stamp_count"] > 0:
                    escalate("WARN")
                    items.append(
                        f"GridMap 消息头存在超前/未来时间戳：{deser['elev_future_stamp_count']} 帧 (min_age={ages[0]:.3f}s)"
                    )
                if max_age > 1.0:
                    escalate("WARN")
                    items.append(
                        f"GridMap 消息头延迟超限：P95={p95*1000:.0f} ms，Max={max_age:.2f} s (> 1.0 s map_timeout)"
                    )
                else:
                    items.append(
                        f"GridMap 消息头延迟：P95={p95*1000:.0f} ms，Max={max_age*1000:.0f} ms (<= 1.0 s)"
                    )

                # v1 NEVER allows a topic-table entry or manifest boolean to bypass INDETERMINATE!
                # True source-scan fusion age requires decoding & pairing an independent fusion diagnostics stream.
                metrics["elevation_source_fusion_age_verifiable"] = False
                escalate("INDETERMINATE")
                items.append(
                    "高程图真实点云源融合年龄【不可判定】：首版验包仅测量 GridMap header.stamp（图发布时刻，"
                    "实机曾记录 10Hz 图头新鲜但底层源点云滞后 ~56s），未接入经解码配对的源融合年龄诊断流，不给出源新鲜绿灯。"
                )

        summary = {
            "PASS": "未发现解码失败、时间窗 TF 断链、NaN/Inf 速度指令或活跃期断流。",
            "WARN": "发现活跃运动期断档或消息头延迟超限告警，请重点复核对应时段。",
            "INDETERMINATE": "未发现明确致命错误，但存在缺乏独立证据的【不可判定】项（如高程图真实源融合年龄或未录平滑流），严禁直接当作绿灯放行。",
            "FAIL": "发现严重异常（反序列化损坏、时间窗 TF 链断裂、NaN/Inf 速度或运动期核心流中断）！",
        }[verdict]
        return ColumnReport(verdict, summary, items, metrics)


def format_report_text(report: BagVerificationReport) -> str:
    ms = report.manifest_summary or {}
    lines = [
        "======================================================================",
        f"Rosbag 三栏自动体检报告  ({report.checked_at})",
        f"包路径  : {report.bag_dir}",
        f"识别模式: {report.profile}  |  运行形态: {report.activity_mode}",
    ]
    if ms.get("manifest_present"):
        git_tag = str(ms.get("git_sha") or "unknown")
        if len(git_tag) > 12:
            git_tag = git_tag[:12]
        if ms.get("git_dirty"):
            git_tag += " (dirty)"
        livo_str = str(ms.get("livo_mode") or "unknown")
        if ms.get("livo_build_id"):
            livo_str += f" [{ms['livo_build_id']}]"
        cfg_str = str(ms.get("params_basename") or ms.get("params_file") or "unknown")
        dom_str = f"ROS_DOMAIN_ID={ms.get('ros_domain_id', '?')} ({ms.get('rmw_implementation', '?')})"
        lines.append(f"版本配置: git={git_tag}  |  LIVO={livo_str}  |  参数={cfg_str}")
        lines.append(f"录制环境: {dom_str}  |  clean_stop={ms.get('clean_stop')}")
    else:
        lines.append("版本配置: 未找到 run_manifest.json（外部或旧版录制包，缺少 Git/配置元数据）")
    lines.append("----------------------------------------------------------------------")

    sections = [
        ("一、文件完整性 (File Integrity)", report.file_integrity),
        ("二、数据可分析性 (Data Analyzability)", report.data_analyzability),
        ("三、发现异常 / 风险快检 (Anomaly Scan)", report.anomaly_scan),
    ]
    for title, col in sections:
        lines.append(f"【{title}】 -> [{col.verdict}] {col.summary}")
        for item in col.items:
            lines.append(f"  • {item}")
        lines.append("----------------------------------------------------------------------")
    lines.append("说明：三栏结果独立展示；INDETERMINATE 代表缺独立证据不可判定，请勿当作放行绿灯。")
    lines.append("======================================================================")
    return "\n".join(lines)
