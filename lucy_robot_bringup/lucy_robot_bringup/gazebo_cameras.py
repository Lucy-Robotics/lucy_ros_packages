# Copyright 2026 Lucy Robotics Team
#
# SPDX-License-Identifier: GPL-3.0-only

from __future__ import annotations

from pathlib import Path

from launch_ros.actions import Node
import yaml


def _text(entry: dict, key: str) -> str:
    value = entry.get(key)
    return value.strip() if isinstance(value, str) else ""


def _is_simulated(camera: dict) -> bool:
    if camera.get("external"):
        return bool(_text(camera, "sim_gz_topic"))
    return bool(camera.get("link"))


def sim_camera_topics(active_yaml: Path) -> list[tuple[str, str]]:
    try:
        data = yaml.safe_load(active_yaml.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError):
        return []
    cameras = data.get("cameras") if isinstance(data, dict) else None
    if not isinstance(cameras, list):
        return []
    return [
        (_text(cam, "topic"), _text(cam, "compressed_topic"))
        for cam in cameras
        if isinstance(cam, dict)
        and _text(cam, "topic")
        and _text(cam, "compressed_topic")
        and _is_simulated(cam)
    ]


def compressor_name(compressed_topic: str) -> str:
    safe = "".join(c if c.isalnum() else "_" for c in compressed_topic).strip("_")
    return "camera_compressor_" + safe


def camera_compressor(ros_distro: str, topic: str, compressed_topic: str) -> Node:
    remappings = [("in", topic), ("out/compressed", compressed_topic)]
    if ros_distro == "humble":
        return Node(
            package="image_transport",
            executable="republish",
            name=compressor_name(compressed_topic),
            arguments=["raw", "compressed"],
            remappings=remappings,
            parameters=[{"use_sim_time": True}],
            output="screen",
        )
    return Node(
        package="image_transport",
        executable="republish",
        name=compressor_name(compressed_topic),
        remappings=remappings,
        parameters=[
            {
                "use_sim_time": True,
                "in_transport": "raw",
                "out_transport": "compressed",
            }
        ],
        output="screen",
    )


def camera_compressors(ros_distro: str, active_yaml: Path) -> list[Node]:
    return [
        camera_compressor(ros_distro, topic, compressed)
        for topic, compressed in sim_camera_topics(active_yaml)
    ]
