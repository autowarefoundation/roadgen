"""3D models from Python, with nothing installed: vertices and faces in, a `.glb` out.

The road, the land and the paint are generated; a sign, a light, a building front is
modelled, by a person, a tool or an AI writing a few lines of Python. `Model` is for
the last: it is given shapes in the frame an asset is modelled in — metres, `z` up,
the foot at the origin, `+x` the way it faces — and writes them as glTF.

    brief = m.brief(sign)                       # how large, facing where
    model = roadgen.modeling.Model("stop sign")
    steel = model.material("Steel", "#9a9ea1", roughness=0.4)
    red = model.material("Red", "#b01c24")
    model.cylinder((0, 0, 0), 0.04, 2.2, steel)
    model.prism([...], 0.03, red, axis="x")
    roadgen.modeling.attach(m, "stop_sign", model, "assets", elements=[sign])

Whatever has Blender at hand can model there instead: `roadgen.blender.model_asset`.
"""

import json
import math
import os
import re
import struct

__all__ = ["Model", "attach", "triangulate"]


def _linear(value):
    return value / 12.92 if value <= 0.04045 else ((value + 0.055) / 1.055) ** 2.4


def _color(color):
    """Linear RGB from linear RGB, or from the `#rrggbb` a picture or a chart gives."""
    if isinstance(color, str):
        text = color.lstrip("#")
        if not re.fullmatch("[0-9a-fA-F]{6}", text):
            raise ValueError("a colour is #rrggbb or three numbers, not %r" % color)
        return tuple(_linear(int(text[i : i + 2], 16) / 255.0) for i in (0, 2, 4))
    red, green, blue = (float(channel) for channel in color)
    return (red, green, blue)


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _minus(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _normal(points):
    """The unit normal of a polygon, by Newell's method, which a collinear first
    corner does not upset; `None` for one of no area."""
    total = [0.0, 0.0, 0.0]
    for a, b in zip(points, list(points[1:]) + [points[0]]):
        for axis, part in enumerate(_cross(a, b)):
            total[axis] += part
    length = math.sqrt(sum(part * part for part in total))
    if length < 1e-15:
        return None
    return tuple(part / length for part in total)


def triangulate(points):
    """A flat polygon's triangles, as triples of indices, by cutting off its ears.

    The corners go anticlockwise seen from the side the face is seen from, and the
    outline may be concave — an L-shaped house — but must not cross itself.
    """
    if len(points) < 3:
        raise ValueError("a face has three corners at least")
    normal = _normal(points)
    if normal is None:
        return []
    drop = max(range(3), key=lambda axis: abs(normal[axis]))
    u, v = ((1, 2), (2, 0), (0, 1))[drop]
    sign = 1.0 if normal[drop] > 0 else -1.0
    flat = [(p[u], p[v] * sign) for p in points]

    def area(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    rest = list(range(len(points)))
    out = []
    while len(rest) > 3:
        for k in range(len(rest)):
            i, j, l = rest[k - 1], rest[k], rest[(k + 1) % len(rest)]
            a, b, c = flat[i], flat[j], flat[l]
            if area(a, b, c) <= 0.0:
                continue
            if any(
                area(a, b, flat[m]) >= 0 and area(b, c, flat[m]) >= 0 and area(c, a, flat[m]) >= 0
                for m in rest
                if m not in (i, j, l) and flat[m] not in (a, b, c)
            ):
                continue
            out.append((i, j, l))
            break
        else:
            # No corner sticks out: what is left is a sliver, and the flattest corner
            # goes without a triangle.
            k = min(
                range(len(rest)),
                key=lambda k: abs(
                    area(flat[rest[k - 1]], flat[rest[k]], flat[rest[(k + 1) % len(rest)]])
                ),
            )
        del rest[k]
    out.append(tuple(rest))
    return out


class Model:
    """A 3D model being made: materials, and faces in them."""

    def __init__(self, name="model"):
        self.name = name
        self._materials = []
        # One list of (corners, normal, uvs) for each material.
        self._faces = []

    def material(self, name, color=(0.8, 0.8, 0.8), roughness=0.8, metallic=0.0, image=None):
        """Adds a material and returns the number faces name it by.

        `color` is linear RGB from 0 to 1, or an sRGB `#rrggbb`. `image` is the path
        of a PNG or a JPEG, whose pixels are multiplied by the colour: a sign's face,
        a photograph of a shopfront. It goes inside the model.

        A traffic light CARLA is to switch has its lamps in materials named `lamp_red`,
        `lamp_amber` and `lamp_green`.
        """
        picture = None
        if image is not None:
            with open(image, "rb") as file:
                picture = file.read()
            if not picture.startswith((b"\x89PNG", b"\xff\xd8")):
                raise ValueError("%s is neither a PNG nor a JPEG" % image)
        self._materials.append((name, _color(color), float(roughness), float(metallic), picture))
        self._faces.append([])
        return len(self._materials) - 1

    def add(self, vertices, faces, material, uvs=None):
        """Adds `faces`, each a list of indices into `vertices`, anticlockwise seen
        from outside; a face of more than three corners is flat, and may be concave.

        `uvs` is a `(u, v)` for each vertex, `v` upwards from the picture's foot.
        Returns the model, so that calls may be chained.
        """
        vertices = [tuple(float(value) for value in vertex) for vertex in vertices]
        if any(len(v) != 3 or not all(map(math.isfinite, v)) for v in vertices):
            raise ValueError("a vertex is three finite numbers")
        if uvs is not None and len(uvs) != len(vertices):
            raise ValueError("%d uvs for %d vertices" % (len(uvs), len(vertices)))
        out = self._faces[material]
        for face in faces:
            face = [int(index) for index in face]
            if min(face) < 0 or max(face) >= len(vertices):
                raise ValueError("face %r names a vertex that is not there" % (face,))
            corners = [vertices[index] for index in face]
            for triangle in triangulate(corners):
                points = [corners[k] for k in triangle]
                normal = _normal(points)
                if normal is None:
                    continue
                mapped = [
                    tuple(map(float, uvs[face[k]])) if uvs is not None else (0.0, 0.0)
                    for k in triangle
                ]
                out.append((points, normal, mapped))
        return self

    def box(self, low, high, material):
        """An upright box between two opposite corners."""
        (a, b, c), (d, e, f) = low, high
        if not (a < d and b < e and c < f):
            raise ValueError("a box's low corner is below its high one on every axis")
        vertices = [(x, y, z) for z in (c, f) for x, y in ((a, b), (d, b), (d, e), (a, e))]
        faces = [
            (3, 2, 1, 0),
            (4, 5, 6, 7),
            (0, 1, 5, 4),
            (1, 2, 6, 5),
            (2, 3, 7, 6),
            (3, 0, 4, 7),
        ]
        return self.add(vertices, faces, material)

    def prism(self, outline, height, material, base=(0.0, 0.0, 0.0), axis="z"):
        """`outline`, a list of plan points, pushed `height` metres along `axis`.

        With `axis="z"` the points are `(x, y)`: a house on its footprint. With `"x"`
        they are `(y, z)` and the shape is a plate facing forward: a sign's. With `"y"`
        they are `(z, x)`.
        """
        order = {"z": (0, 1, 2), "x": (1, 2, 0), "y": (2, 0, 1)}[axis]
        points = [tuple(map(float, point)) for point in outline]
        turned = sum(
            a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1])
        )
        if turned < 0:
            points.reverse()

        def at(point, along):
            vertex = [0.0, 0.0, 0.0]
            vertex[order[0]], vertex[order[1]], vertex[order[2]] = point[0], point[1], along
            return tuple(value + float(shift) for value, shift in zip(vertex, base))

        count = len(points)
        low, high = sorted((0.0, float(height)))
        vertices = [at(p, low) for p in points] + [at(p, high) for p in points]
        faces = [tuple(reversed(range(count))), tuple(range(count, 2 * count))]
        for i in range(count):
            j = (i + 1) % count
            faces.append((i, j, count + j, count + i))
        return self.add(vertices, faces, material)

    def cylinder(self, base, radius, height, material, axis="z", segments=16):
        """A round post of `radius` from `base`, `height` metres along `axis`."""
        circle = [
            (
                radius * math.cos(2 * math.pi * k / segments),
                radius * math.sin(2 * math.pi * k / segments),
            )
            for k in range(segments)
        ]
        return self.prism(circle, height, material, base=base, axis=axis)

    def panel(self, centre, width, height, material, both_sides=False):
        """An upright rectangle facing `+x`, the whole of the material's picture on it
        the right way round for whoever looks at it."""
        x, y, z = centre
        # Seen from +x, the viewer's right is +y.
        vertices = [
            (x, y - width / 2, z - height / 2),
            (x, y + width / 2, z - height / 2),
            (x, y + width / 2, z + height / 2),
            (x, y - width / 2, z + height / 2),
        ]
        uvs = [(0, 0), (1, 0), (1, 1), (0, 1)]
        faces = [(0, 1, 2, 3)] + ([(3, 2, 1, 0)] if both_sides else [])
        return self.add(vertices, faces, material, uvs)

    @property
    def triangle_count(self):
        return sum(map(len, self._faces))

    def bounds(self):
        """The low and the high corner of the model."""
        points = [p for faces in self._faces for points, _, _ in faces for p in points]
        if not points:
            raise ValueError("the model has no faces")
        return tuple(map(min, zip(*points))), tuple(map(max, zip(*points)))

    def to_glb(self):
        """The model as the bytes of a `.glb`. The same model is the same bytes."""
        if not self.triangle_count:
            raise ValueError("the model has no faces")
        binary = bytearray()
        views, accessors, primitives, images = [], [], [], []

        def view(data):
            while len(binary) % 4:
                binary.append(0)
            views.append({"buffer": 0, "byteOffset": len(binary), "byteLength": len(data)})
            binary.extend(data)
            return len(views) - 1

        def accessor(rows, kind, bounded=False):
            flat = [value for row in rows for value in row]
            data = struct.pack("<%df" % len(flat), *flat)
            entry = {
                "bufferView": view(data),
                "componentType": 5126,
                "count": len(rows),
                "type": kind,
            }
            if bounded:
                # Of the numbers as stored, which is what a validator compares.
                stored = struct.unpack("<%df" % len(flat), data)
                entry["min"] = [min(stored[axis::3]) for axis in range(3)]
                entry["max"] = [max(stored[axis::3]) for axis in range(3)]
            accessors.append(entry)
            return len(accessors) - 1

        materials = []
        for name, color, roughness, metallic, picture in self._materials:
            surface = {
                "baseColorFactor": [*color, 1.0],
                "metallicFactor": metallic,
                "roughnessFactor": roughness,
            }
            if picture is not None:
                kind = "image/png" if picture.startswith(b"\x89PNG") else "image/jpeg"
                surface["baseColorTexture"] = {"index": len(images)}
                images.append({"bufferView": view(picture), "mimeType": kind})
            materials.append({"name": name, "pbrMetallicRoughness": surface})
        for index, faces in enumerate(self._faces):
            if not faces:
                continue
            # z up to glTF's y up.
            points = [(x, z, -y) for corners, _, _ in faces for x, y, z in corners]
            normals = [(n[0], n[2], -n[1]) for _, n, _ in faces for _ in range(3)]
            uvs = [(u, 1.0 - v) for _, _, mapped in faces for u, v in mapped]
            primitives.append(
                {
                    "attributes": {
                        "POSITION": accessor(points, "VEC3", bounded=True),
                        "NORMAL": accessor(normals, "VEC3"),
                        "TEXCOORD_0": accessor(uvs, "VEC2"),
                    },
                    "material": index,
                }
            )
        while len(binary) % 4:
            binary.append(0)
        document = {
            "asset": {"version": "2.0", "generator": "roadgen"},
            "scene": 0,
            "scenes": [{"nodes": [0]}],
            "nodes": [{"name": self.name, "mesh": 0}],
            "meshes": [{"name": self.name, "primitives": primitives}],
            "materials": materials,
            "accessors": accessors,
            "bufferViews": views,
            "buffers": [{"byteLength": len(binary)}],
        }
        if images:
            document["images"] = images
            document["textures"] = [{"source": index} for index in range(len(images))]
        text = json.dumps(document, separators=(",", ":")).encode()
        text += b" " * (-len(text) % 4)
        size = 12 + 8 + len(text) + 8 + len(binary)
        return b"".join(
            (
                struct.pack("<4sII", b"glTF", 2, size),
                struct.pack("<I4s", len(text), b"JSON"),
                text,
                struct.pack("<I4s", len(binary), b"BIN\0"),
                bytes(binary),
            )
        )

    def save(self, path):
        """Writes the model as a `.glb`, and returns the path."""
        path = os.fspath(path)
        if not path.lower().endswith(".glb"):
            raise ValueError("a model is written as .glb, not %s" % path)
        data = self.to_glb()
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "wb") as file:
            file.write(data)
        return path


def attach(road_map, asset_id, model, directory="assets", **placement):
    """Writes `model` into `directory`, under the map's `asset_root`, and puts it on
    the map: `Map.add_asset` with the file made first. `placement` is that method's
    `elements`, `position`, `heading` and the rest. Returns the asset's ID.
    """
    name = asset_id[len("asset/") :] if asset_id.startswith("asset/") else asset_id
    file = "%s/%s.glb" % (
        os.fspath(directory).replace(os.sep, "/").rstrip("/"),
        re.sub(r"[^A-Za-z0-9._-]+", "_", name),
    )
    model.save(os.path.join(os.fspath(road_map.asset_root), file))
    return road_map.add_asset(asset_id, file, **placement)
