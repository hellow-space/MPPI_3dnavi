"""Three-column post-recording rosbag2 inspector (File Integrity / Data Analyzability / Anomalies)."""

from __future__ import annotations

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


class BagVerifier:
    """Evaluates a recorded rosbag2 directory across 3 independent diagnostic dimensions."""

    def __init__(self, sqlite_check_timeout_s: float = 5.0) -> None:
        self.sqlite_check_timeout_s = sqlite_check_timeout_s

    def verify(self, bag_dir: str | Path) -> BagVerificationReport:
        bag_path = Path(bag_dir).resolve()
        manifest = self._load_manifest(bag_path)

        # 1. File integrity + raw SQLite index extraction
        file_col, db_files, meta_info = self._check_file_integrity(bag_path, manifest)

        if file_col.verdict == "FAIL" and not db_files:
            empty_data = ColumnReport(
                verdict="FAIL",
                summary="因存储分片缺失或无法读取，无法进行话题覆盖度分析。",
            )
            empty_anom = ColumnReport(
                verdict="INDETERMINATE",
                summary="因包文件不完整，跳过内容反序列化异常扫描。",
            )
            return BagVerificationReport(
                bag_dir=str(bag_path),
                checked_at=utc_now_iso(),
                profile=str(manifest.get("profile") or "unknown"),
                activity_mode="unknown",
                file_integrity=file_col,
                data_analyzability=empty_data,
                anomaly_scan=empty_anom,
            )

        topic_meta, topic_timestamps = self._read_sqlite_timestamps(db_files)
        profile = self._infer_profile(manifest, set(topic_meta.keys()))

        # 2. Content deserialize scan (TF chain, cmd_vel NaN/Inf, active window, elevation stamp)
        deser = self._scan_serialized_messages(db_files, topic_meta)
        activity_mode = self._infer_activity_mode(topic_timestamps, deser)

        # 3. Data analyzability column
        data_col = self._check_data_analyzability(
            profile=profile,
            activity_mode=activity_mode,
            topic_meta=topic_meta,
            topic_timestamps=topic_timestamps,
        )

        # 4. Anomaly column
        anom_col = self._check_anomalies(
            profile=profile,
            activity_mode=activity_mode,
            topic_timestamps=topic_timestamps,
            deser=deser,
        )

        return BagVerificationReport(
            bag_dir=str(bag_path),
            checked_at=utc_now_iso(),
            profile=profile,
            activity_mode=activity_mode,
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

        if manifest.get("clean_stop") is False:
            escalate("FAIL")
            items.append("停录标记：不完整（recorder 超时未正常退出，metadata 或尾部数据可能缺失）")
        elif manifest.get("clean_stop") is True:
            items.append("停录标记：SIGINT 优雅退出落盘")

        meta_file = bag_path / "metadata.yaml"
        if not meta_file.is_file():
            return (
                ColumnReport("FAIL", "缺少 metadata.yaml（录包可能被强杀或尚未完成写盘）", items, metrics),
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
                qc_state, qc_msg = _run_sqlite_quick_check(fp, timeout_s=self.sqlite_check_timeout_s)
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

        # Cross-check message count & span against SQLite messages table if .db3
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
                            min_ts = int(row[1]) if min_ts is None else min(min_ts, int(row[1]))
                        if row[2] is not None:
                            max_ts = int(row[2]) if max_ts is None else max(max_ts, int(row[2]))
                metrics["sqlite_message_count"] = sql_count
                sql_dur_s = ((max_ts - min_ts) / 1e9) if (min_ts is not None and max_ts is not None) else 0.0
                metrics["sqlite_duration_s"] = round(sql_dur_s, 3)

                if sql_count == 0:
                    escalate("FAIL")
                    items.append("包内总消息数为 0 帧")
                elif sql_count != meta_count:
                    escalate("WARN")
                    items.append(
                        f"消息计数不一致：metadata={meta_count} vs sqlite={sql_count}"
                    )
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
    ) -> Tuple[Dict[str, str], Dict[str, List[int]]]:
        topic_types: Dict[str, str] = {}
        timestamps: Dict[str, List[int]] = defaultdict(list)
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
            except sqlite3.Error:
                continue
        for tname in timestamps:
            timestamps[tname].sort()
        return topic_types, dict(timestamps)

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
        nav_triggers = ("/goal_pose", "/plan", "/command/cmd_twist", "/trajectories")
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
        topic_meta: Dict[str, str],
        topic_timestamps: Dict[str, List[int]],
    ) -> ColumnReport:
        items: List[str] = []
        metrics: Dict[str, Any] = {"topics": {}}
        verdict = "PASS"

        def escalate(new_v: str) -> None:
            nonlocal verdict
            rank = {"PASS": 0, "WARN": 1, "INDETERMINATE": 2, "FAIL": 3}
            if rank[new_v] > rank[verdict]:
                verdict = new_v

        all_ts = [ts for seq in topic_timestamps.values() for ts in seq]
        if not all_ts:
            return ColumnReport("FAIL", "包内无任何可读话题消息。")

        bag_start_ns = min(all_ts)
        bag_end_ns = max(all_ts)
        bag_dur_s = max(0.0, (bag_end_ns - bag_start_ns) / 1e9)
        metrics["bag_duration_s"] = round(bag_dur_s, 3)
        items.append(
            f"识别工况：profile={profile}，状态={'实际导航态' if activity_mode == 'active_navigation' else '静态/待机态'}，总跨度 {bag_dur_s:.2f}s"
        )

        is_25d = profile in ("height_obstacle", "height_jump")

        # Continuous required streams: (topic, min_hz, max_allowed_gap_s)
        continuous_specs: List[Tuple[str, float, float]] = [
            ("/aft_mapped_to_init", 5.0, 1.0),
            ("/tf", 5.0, 1.0),
            ("/cmd_vel", 8.0, 1.0),
            ("/local_costmap/costmap", 1.5, 2.5),
            ("/global_costmap/costmap", 0.3, 5.0),
        ]
        if is_25d:
            continuous_specs.extend(
                [
                    ("/cloud_registered", 4.0, 1.2),
                    ("/elevation_mapping_node/elevation_map", 4.0, 1.2),
                ]
            )

        for topic, min_hz, max_gap_limit in continuous_specs:
            seq = topic_timestamps.get(topic, [])
            cnt = len(seq)
            if cnt == 0:
                escalate("FAIL")
                items.append(f"[缺失 0 帧] {topic}")
                metrics["topics"][topic] = {"count": 0}
                continue

            span_s = (seq[-1] - seq[0]) / 1e9 if cnt > 1 else 0.0
            hz = ((cnt - 1) / span_s) if span_s > 0.05 else float(cnt)
            cov = (span_s / bag_dur_s) if bag_dur_s >= 2.0 else 1.0
            gaps = [(seq[i] - seq[i - 1]) / 1e9 for i in range(1, cnt)]
            lead_gap = (seq[0] - bag_start_ns) / 1e9
            tail_gap = (bag_end_ns - seq[-1]) / 1e9
            max_gap = max(gaps + [lead_gap, tail_gap]) if bag_dur_s >= 1.5 else (max(gaps) if gaps else 0.0)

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
        for latched in ("/tf_static", "/map"):
            cnt = len(topic_timestamps.get(latched, []))
            metrics["topics"][latched] = {"count": cnt}
            if cnt == 0:
                escalate("WARN" if latched == "/map" else "FAIL")
                items.append(f"[缺失 0 帧] {latched}（静态锁存话题需至少 1 帧，不设频率下限）")
            else:
                items.append(f"[正常] {latched}: {cnt} 帧（静态锁存话题，不设频率下限）")

        # Navigation-only streams: do NOT false-alarm during static/idle bags!
        nav_streams = ("/command/cmd_twist", "/plan")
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
            items.append("待机/静态包：未发目标，不将 /command/cmd_twist 与 /plan 的 0 帧判为异常。")

        summary = {
            "PASS": "核心必录话题齐全、时间覆盖与频率正常，可直接用于离线回放与定位/控制诊断。",
            "WARN": "核心话题可分析，但存在频率偏低、局部断档或次要话题缺帧，分析时需留意。",
            "FAIL": "缺少关键必录流（如定位、动态 TF、高程图或 /cmd_vel），无法支撑完整分析。",
            "INDETERMINATE": "部分话题可分析性无法判定。",
        }[verdict]
        return ColumnReport(verdict, summary, items, metrics)

    def _scan_serialized_messages(
        self, db_files: List[Path], topic_meta: Dict[str, str]
    ) -> Dict[str, Any]:
        """Deserialize key messages (TF, Twist, GridMap) when ROS Python runtime is available."""
        info: Dict[str, Any] = {
            "deserializer_available": False,
            "tf_edges": set(),
            "nan_inf_topics": set(),
            "nonzero_cmd_count": 0,
            "first_nonzero_cmd_ns": None,
            "last_nonzero_cmd_ns": None,
            "max_abs_vx": 0.0,
            "max_abs_wz": 0.0,
            "elev_msg_count": 0,
            "elev_stamped_count": 0,
            "elev_ages_s": [],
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
            "/elevation_mapping_node/elevation_map",
        }
        msg_classes: Dict[str, Any] = {}
        for tname in target_topics:
            ttype = topic_meta.get(tname)
            if ttype:
                try:
                    msg_classes[tname] = get_message(ttype)
                except Exception:
                    pass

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
                    try:
                        msg = deserialize_message(bytes(blob), cls)
                    except Exception:
                        continue

                    if tname in ("/tf", "/tf_static"):
                        for tr in getattr(msg, "transforms", ()):
                            parent = (tr.header.frame_id or "").lstrip("/")
                            child = (tr.child_frame_id or "").lstrip("/")
                            if parent and child:
                                info["tf_edges"].add((parent, child))

                    elif tname in ("/cmd_vel", "/command/cmd_twist"):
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
                                    info["first_nonzero_cmd_ns"] = int(ts_ns)
                                info["last_nonzero_cmd_ns"] = int(ts_ns)

                    elif tname == "/elevation_mapping_node/elevation_map":
                        info["elev_msg_count"] += 1
                        hdr = getattr(getattr(msg, "info", None), "header", None) or getattr(
                            msg, "header", None
                        )
                        if hdr is not None:
                            st = hdr.stamp
                            st_ns = int(st.sec) * 1_000_000_000 + int(st.nanosec)
                            if st_ns > 0:
                                info["elev_stamped_count"] += 1
                                age_s = (int(ts_ns) - st_ns) / 1e9
                                info["elev_ages_s"].append(age_s)
                conn.close()
            except sqlite3.Error:
                continue

        return info

    def _check_anomalies(
        self,
        *,
        profile: str,
        activity_mode: str,
        topic_timestamps: Dict[str, List[int]],
        deser: Dict[str, Any],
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

        # 1. TF chain reachability: map -> ... -> base_link
        edges: Set[Tuple[str, str]] = deser["tf_edges"]
        adj: Dict[str, Set[str]] = defaultdict(set)
        for u, v in edges:
            adj[u].add(v)
            adj[v].add(u)
        reachable = False
        if "map" in adj and "base_link" in adj:
            q = deque(["map"])
            seen = {"map"}
            while q:
                cur = q.popleft()
                if cur == "base_link":
                    reachable = True
                    break
                for nxt in adj[cur]:
                    if nxt not in seen:
                        seen.add(nxt)
                        q.append(nxt)
        metrics["tf_map_to_base_link_reconstructable"] = reachable
        if reachable:
            items.append("TF 链检查：map <-> base_link 可完整重建。")
        else:
            escalate("FAIL")
            items.append("TF 链断裂：无法从 /tf + /tf_static 重建 map 到 base_link 变换！")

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

        # 3. Stream dropout during active motion window
        t0_ns = deser.get("first_nonzero_cmd_ns")
        t1_ns = deser.get("last_nonzero_cmd_ns")
        if activity_mode == "active_navigation" and t0_ns is not None and t1_ns is not None and t1_ns > t0_ns:
            watch = ["/aft_mapped_to_init", "/tf"]
            if profile in ("height_obstacle", "height_jump"):
                watch.append("/elevation_mapping_node/elevation_map")
            for topic in watch:
                seq = topic_timestamps.get(topic, [])
                in_win = [ts for ts in seq if t0_ns <= ts <= t1_ns]
                if not in_win:
                    escalate("FAIL")
                    items.append(f"活跃运动期断链：{topic} 在有速度输出期间为 0 帧！")
                    continue
                pts = [t0_ns] + in_win + [t1_ns]
                max_win_gap = max((pts[i] - pts[i - 1]) / 1e9 for i in range(1, len(pts)))
                if max_win_gap > 1.0:
                    escalate("WARN")
                    items.append(
                        f"活跃运动期空档：{topic} 在机器人运动期间出现 {max_win_gap:.2f}s (>1.0s) 断流！"
                    )

        # 4. Elevation map source timestamp check (2.5D only)
        if profile in ("height_obstacle", "height_jump"):
            elev_cnt = deser["elev_msg_count"]
            stamped_cnt = deser["elev_stamped_count"]
            if elev_cnt > 0 and stamped_cnt == 0:
                escalate("INDETERMINATE")
                items.append("高程图源时间戳缺失（header.stamp 全为 0）：源观测延迟【不可判定】。")
            elif stamped_cnt > 0:
                ages = sorted(deser["elev_ages_s"])
                p95 = ages[min(len(ages) - 1, int(0.95 * len(ages)))]
                max_age = ages[-1]
                metrics["elevation_stamp_age_p95_s"] = round(p95, 3)
                metrics["elevation_stamp_age_max_s"] = round(max_age, 3)
                if max_age > 1.0:
                    escalate("WARN")
                    items.append(
                        f"高程图源时间戳延迟偏高：P95={p95*1000:.0f} ms，Max={max_age:.2f} s (> 1.0 s map_timeout)"
                    )
                else:
                    items.append(
                        f"高程图源时间戳延迟正常：P95={p95*1000:.0f} ms，Max={max_age*1000:.0f} ms"
                    )

        summary = {
            "PASS": "未发现 TF 断链、NaN/Inf 速度指令或活跃期严重断流。",
            "WARN": "发现活跃运动期数据断流或高程图年龄超限告警，请重点复核对应时段。",
            "INDETERMINATE": "存在源时间戳缺失或环境限制导致的【不可判定】项（不能直接视为无异常放行）。",
            "FAIL": "发现严重异常（TF 链断裂、NaN/Inf 速度或运动期核心流中断）！",
        }[verdict]
        return ColumnReport(verdict, summary, items, metrics)


def format_report_text(report: BagVerificationReport) -> str:
    lines = [
        "======================================================================",
        f"Rosbag 三栏自动体检报告  ({report.checked_at})",
        f"包路径: {report.bag_dir}",
        f"识别模式: {report.profile}  |  运行形态: {report.activity_mode}",
        "----------------------------------------------------------------------",
    ]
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
    lines.append("说明：三栏结果独立展示；请勿将单栏 PASS 当作实机安全放行绿灯。")
    lines.append("======================================================================")
    return "\n".join(lines)
