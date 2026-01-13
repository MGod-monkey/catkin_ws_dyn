#!/usr/bin/env python3
import argparse
import signal
import subprocess
import sys
import time
import yaml

from datetime import datetime
from pathlib import Path

from rosgraph.masterapi import Master


TARGET_TOPICS = [
    "/dynamic_sphere/pose_py",
    "/obj_states_pose",
    "/ball_tracking_pose",
    "/dynamic_person/pose_py",
    "/dynamic_obstacles/pose_py",
]
EVO_REF_TOPIC = "/dynamic_person/pose_py"
DEFAULT_PREFIX = "tracking"
DEFAULT_WARMUP = 5.0
DEFAULT_CHECK_TIMEOUT = 30.0


TRACKER_CMD = [
    "rosrun",
    "gazebo_sim",
    "dynamic_object_tracker_py.py",
]


def wait_for_topics(topics, timeout_sec):
    master = Master("/tracking_pipeline")
    start = time.time()
    usable = []

    while time.time() - start < timeout_sec:
        try:
            published = {name for name, _ in master.getPublishedTopics("")}
        except Exception:
            time.sleep(0.5)
            continue

        usable = [topic for topic in topics if topic in published]
        if usable:
            break
        time.sleep(0.5)

    return usable


def start_tracker():
    print("[INFO] 启动 dynamic_object_tracker_py 节点")
    return subprocess.Popen(TRACKER_CMD)


def start_rosbag(bag_file, topics, duration):
    cmd = ["rosbag", "record", "-O", str(bag_file), "--lz4"]
    if duration is not None:
        cmd += ["--duration", str(duration)]
    cmd.extend(topics)
    print("[INFO] rosbag 命令:", " ".join(cmd))
    return subprocess.Popen(cmd)


def get_topics_in_bag(bag_file):
    info_yaml = subprocess.check_output(["rosbag", "info", "--yaml", str(bag_file)])
    info = yaml.safe_load(info_yaml)
    topics = []
    for entry in info.get("topics", []):
        if entry.get("messages", 0) > 0:
            topics.append(entry["topic"])
    return topics


def run_evo_traj(bag_file, topics, save_as_tum=True):
    if not topics:
        print("[WARN] 没有可用于 evo_traj 的话题")
        return False

    cmd = ["evo_traj", "bag", str(bag_file)] + topics
    if save_as_tum:
        cmd.append("--save_as_tum")
    print("[INFO] 运行:", " ".join(cmd))
    subprocess.check_call(cmd)
    return True


def run_evo_compare(bag_file, topics, ref_topic):
    if ref_topic not in topics:
        print(f"[WARN] 参考轨迹 {ref_topic} 不在当前包中，跳过对齐比较")
        return

    cmd = [
        "evo_traj",
        "bag",
        str(bag_file),
        *topics,
        "-a",
        "--ref",
        ref_topic,
        "-v",
        "--full_check",
        "--plot",
        "--plot_mode",
        "xyz",
    ]
    print("[INFO] 运行:", " ".join(cmd))
    subprocess.check_call(cmd)


def parse_args():
    parser = argparse.ArgumentParser(
        description="一键执行动态小球跟踪的录包与后处理流水线",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument(
        "output_dir",
        type=Path,
        help="bag 与 TUM 结果保存目录",
    )
    parser.add_argument(
        "--prefix",
        default=DEFAULT_PREFIX,
        help="bag 文件名前缀",
    )
    parser.add_argument(
        "--warmup",
        type=float,
        default=DEFAULT_WARMUP,
        help="启动 tracker 后等待的话题准备时间 (秒)",
    )
    parser.add_argument(
        "--check-timeout",
        type=float,
        default=DEFAULT_CHECK_TIMEOUT,
        help="在话题应出现的最大等待时间 (秒)",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=None,
        help="rosbag 固定录制时长 (秒)。留空则需手动 Ctrl+C 结束",
    )
    parser.add_argument(
        "--skip-tracker",
        action="store_true",
        help="跳过启动 tracker 节点（若已手动启动）",
    )
    return parser.parse_args()


def main():
    args = parse_args()

    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    bag_file = output_dir / f"{args.prefix}_{timestamp}.bag"

    tracker_proc = None
    if not args.skip_tracker:
        try:
            tracker_proc = start_tracker()
        except Exception as exc:
            print(f"[WARN] 启动 tracker 失败: {exc}，继续录包")
    time.sleep(max(args.warmup, 0.0))

    print("[INFO] 检查话题是否在线...")
    usable_topics = wait_for_topics(TARGET_TOPICS, args.check_timeout)
    if usable_topics:
        print("[INFO] 可用话题:", usable_topics)
    else:
        print("[WARN] 在超时前未检测到目标话题，将继续尝试录制全部目标列表")
        usable_topics = TARGET_TOPICS

    bag_proc = start_rosbag(bag_file, usable_topics, args.duration)
    print(f"[INFO] 正在录包 -> {bag_file}")

    try:
        bag_proc.wait()
    except KeyboardInterrupt:
        print("[INFO] 捕获 Ctrl+C，停止录包...")
        bag_proc.send_signal(signal.SIGINT)
        bag_proc.wait()

    print("[INFO] rosbag 完成，关闭 tracker 节点")
    if tracker_proc:
        tracker_proc.send_signal(signal.SIGINT)
        tracker_proc.wait()

    recorded_topics = get_topics_in_bag(bag_file)
    print("[INFO] bag 中包含话题:", recorded_topics)

    evo_topics = [topic for topic in recorded_topics if topic in TARGET_TOPICS]
    run_evo_traj(bag_file, evo_topics, save_as_tum=True)
    run_evo_compare(bag_file, evo_topics, EVO_REF_TOPIC)

    print("[INFO] 流水线执行完成 ->", bag_file)


if __name__ == "__main__":
    try:
        main()
    except subprocess.CalledProcessError as exc:
        print(f"[ERROR] 外部命令执行失败: {exc}")
        sys.exit(exc.returncode)
    except KeyboardInterrupt:
        print("[INFO] 用户中断")

