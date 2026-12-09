# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Convert raw NV12, NV21, and NV24 ROS images to RGB8."""

from functools import partial

import rclpy
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import qos_profile_sensor_data
from rclpy.topic_or_service_is_hidden import topic_or_service_is_hidden
from sensor_msgs.msg import Image

from .nv_image import NV_ENCODINGS, nv_image_to_rgb

IMAGE_TYPE = "sensor_msgs/msg/Image"


class ImageConverter(Node):
    """Publish an RGB8 image topic for each input carrying a supported NV encoding."""

    def __init__(self):
        """Subscribe to the selected input or discover Image publishers."""
        super().__init__("image_converter")
        input_topic = self.declare_parameter("input_topic", "").value.strip()
        output_topic = self.declare_parameter("output_topic", "").value.strip()
        discovery_period = self.declare_parameter("discovery_period", 1.0).value
        # Each subscribed input gets a publisher only after its first valid NV image.
        self._publishers_by_input: dict[str, Publisher | None] = {}

        if input_topic:
            resolved_input = self.resolve_topic_name(input_topic)
            output_topic = output_topic or resolved_input + "/raw"
            if self.resolve_topic_name(output_topic) == resolved_input:
                raise ValueError("input_topic and output_topic must resolve to different topics")
            self._subscribe(input_topic, output_topic)
        else:
            if output_topic:
                self.get_logger().warning("Ignoring output_topic because input_topic is empty.")
            self._discovery_timer = self.create_timer(max(discovery_period, 0.1), self._discover_topics)
            self._discover_topics()

    def _discover_topics(self) -> None:
        """Subscribe to Image publishers, excluding this node's RGB8 outputs."""
        for topic_name, topic_types in self.get_topic_names_and_types():
            if topic_or_service_is_hidden(topic_name):
                continue
            if IMAGE_TYPE not in topic_types or topic_name in self._publishers_by_input:
                continue
            if not any(
                info.topic_type == IMAGE_TYPE
                and (info.node_name, info.node_namespace) != (self.get_name(), self.get_namespace())
                for info in self.get_publishers_info_by_topic(topic_name)
            ):
                continue
            output_topic = topic_name + "/raw"
            if self.resolve_topic_name(output_topic) == self.resolve_topic_name(topic_name):
                self.get_logger().warning(f"Skipping {topic_name}: output remaps to the input", once=True)
                continue
            self._subscribe(topic_name, output_topic)

    def _subscribe(self, input_topic: str, output_topic: str) -> None:
        """Subscribe with camera sensor QoS and wait for an NV image."""
        self.create_subscription(
            Image, input_topic, partial(self._on_image, input_topic, output_topic), qos_profile_sensor_data
        )
        self._publishers_by_input[input_topic] = None

    def _on_image(self, input_topic: str, output_topic: str, msg: Image) -> None:
        """Convert a supported frame, preserving its header and dimensions."""
        encoding = msg.encoding.strip().lower()
        if encoding not in NV_ENCODINGS:
            return
        try:
            rgb = nv_image_to_rgb(msg)
        except ValueError as exc:
            self.get_logger().warning(
                f"Skipping invalid {encoding} image on {input_topic}: {exc}", throttle_duration_sec=5.0
            )
            return

        publisher = self._publishers_by_input[input_topic]
        if publisher is None:
            publisher = self.create_publisher(Image, output_topic, 10)
            self._publishers_by_input[input_topic] = publisher

        out_msg = Image()
        out_msg.header = msg.header
        out_msg.height = msg.height
        out_msg.width = msg.width
        out_msg.encoding = "rgb8"
        out_msg.is_bigendian = 0
        out_msg.step = msg.width * 3
        out_msg.data = rgb.tobytes()
        publisher.publish(out_msg)


def main(args=None):
    """Run the raw image converter node."""
    rclpy.init(args=args)
    node = ImageConverter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
