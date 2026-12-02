# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
"""Make the pictures of GLB files smaller, in place.

Blender exports every picture as PNG, because it holds them with 4 channels.
This script saves each opaque picture (alpha 255 everywhere) as a JPEG, and
the others as an optimized PNG. Hair, eyebrows and eyelashes keep their alpha.
It needs Pillow:

    python3 compress_glb.py ../data/people/woman.glb ../data/people/man.glb
"""

import io
import json
import struct
import sys

from PIL import Image

JPEG_QUALITY = 85


def read_glb(path):
    """Return the JSON chunk (as a dict) and the binary chunk of a GLB file."""
    with open(path, "rb") as file:
        data = file.read()
    length = struct.unpack_from("<I", data, 12)[0]
    gltf = json.loads(data[20:20 + length])
    offset = 20 + length
    binary = b""
    if offset < len(data):
        size = struct.unpack_from("<I", data, offset)[0]
        binary = data[offset + 8:offset + 8 + size]
    return gltf, binary


def write_glb(path, gltf, binary):
    """Write a GLB file, chunks padded to 4 bytes."""
    text = json.dumps(gltf, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    binary += b"\0" * (-len(binary) % 4)
    total = 12 + 8 + len(text) + 8 + len(binary)
    with open(path, "wb") as file:
        file.write(struct.pack("<III", 0x46546C67, 2, total))
        file.write(struct.pack("<II", len(text), 0x4E4F534A) + text)
        file.write(struct.pack("<II", len(binary), 0x004E4942) + binary)


def compress(data):
    """Return the new bytes and MIME type of one picture."""
    image = Image.open(io.BytesIO(data))
    image.load()
    if image.mode in ("RGBA", "LA") and image.getchannel("A").getextrema()[0] < 255:
        out = io.BytesIO()
        image.save(out, "PNG", optimize=True)
        return out.getvalue(), "image/png"
    out = io.BytesIO()
    image.convert("RGB").save(out, "JPEG", quality=JPEG_QUALITY, optimize=True)
    return out.getvalue(), "image/jpeg"


def main(paths):
    for path in paths:
        gltf, binary = read_glb(path)
        views = gltf["bufferViews"]
        pictures = {}
        for image in gltf.get("images", []):
            if "bufferView" not in image:
                continue
            view = views[image["bufferView"]]
            start = view.get("byteOffset", 0)
            data, mime = compress(binary[start:start + view["byteLength"]])
            if len(data) < view["byteLength"]:
                pictures[image["bufferView"]] = data
                image["mimeType"] = mime
        # Write the buffer views again, one after the other.
        out = bytearray()
        for index, view in enumerate(views):
            start = view.get("byteOffset", 0)
            data = pictures.get(index, binary[start:start + view["byteLength"]])
            out += b"\0" * (-len(out) % 4)
            view["byteOffset"] = len(out)
            view["byteLength"] = len(data)
            out += data
        gltf["buffers"][0]["byteLength"] = len(out)
        before = len(binary)
        write_glb(path, gltf, bytes(out))
        print("compress_glb: %s %.1f MB -> %.1f MB" % (path, before / 1e6, len(out) / 1e6))


if __name__ == "__main__":
    main(sys.argv[1:])
