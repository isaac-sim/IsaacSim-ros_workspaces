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

"""Convert semi-planar camera images to RGB using limited-range BT.601."""

import av
import numpy as np
from sensor_msgs.msg import Image

NV_ENCODINGS = frozenset({"nv12", "nv21", "nv24"})


def nv_image_to_rgb(msg: Image) -> np.ndarray:
    """Return a packed (height, width, 3) RGB array for an NV12, NV21 or NV24 image."""
    encoding = msg.encoding.strip().lower()
    if encoding not in NV_ENCODINGS:
        raise ValueError(f"Unsupported image encoding '{msg.encoding}'")
    width, height, step = msg.width, msg.height, msg.step
    if width <= 0 or height <= 0 or step < width:
        raise ValueError(f"Invalid {encoding} dimensions {width}x{height} or row step {step}")
    block_size = 1 if encoding == "nv24" else 2
    if width % block_size or height % block_size:
        raise ValueError(f"{encoding} requires even dimensions, got {width}x{height}")

    luma_size = height * step
    chroma_rows = height // block_size
    chroma_stride = step * 2 if encoding == "nv24" else step
    expected_size = luma_size + chroma_rows * chroma_stride
    data = msg.data
    if len(data) != expected_size:
        raise ValueError(f"{encoding} payload has {len(data)} bytes, expected {expected_size}")
    # Lyrical can deliver native ROSIDL buffers, which materialize their data through to_bytes().
    packed = np.frombuffer(data.to_bytes() if hasattr(data, "to_bytes") else data, dtype=np.uint8)
    frame = av.VideoFrame(width, height, encoding)
    # ROS row padding and FFmpeg's aligned plane strides can differ.
    for plane, source, stride, row_bytes in (
        (frame.planes[0], packed[:luma_size], step, width),
        (frame.planes[1], packed[luma_size:], chroma_stride, 2 * (width // block_size)),
    ):
        src_rows = source.reshape(plane.height, stride)
        dst_rows = np.frombuffer(plane, dtype=np.uint8).reshape(plane.height, plane.line_size)
        dst_rows[:, :row_bytes] = src_rows[:, :row_bytes]

    # POINT preserves chroma blocks. The 16-bit RGB path also clips out-of-gamut colors before quantization.
    rgb16 = frame.to_ndarray(format="rgb48le", src_colorspace="ITU601", interpolation="POINT")
    return (rgb16 >> 8).astype(np.uint8)
