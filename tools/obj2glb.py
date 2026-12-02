#!/usr/bin/env python3
"""Convert a 3D scan (OBJ with an optional JPG texture through its MTL) into
binary glTF (.glb) for the ecusim 3D view. Stdlib only.

Scans from the OpenGK repository are in millimetres; the output is in
metres, centred on the mesh's bounding box (the offset is kept in the node's
translation, so parts scanned in one frame stay where they were).

Optional vertex-clustering decimation (--grid MM) for very large scans.

Usage: python3 -I tools/obj2glb.py IN.obj OUT.glb [--grid MM] [--no-texture]
"""
import json, os, struct, sys
from array import array


def load_obj(path):
    """Vertices and texture coordinates; faces are streamed by faces()."""
    v, vt = array("f"), array("f")
    mtllib = None
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                p = line.split()
                v.extend((float(p[1]), float(p[2]), float(p[3])))
            elif line.startswith("vt "):
                p = line.split()
                vt.extend((float(p[1]), float(p[2])))
            elif line.startswith("mtllib "):
                mtllib = line.split(None, 1)[1].strip()
    return v, vt, mtllib


def faces(path):
    """Triangles as ((v, vt), (v, vt), (v, vt)), 1-based or negative."""
    with open(path) as f:
        for line in f:
            if not line.startswith("f "):
                continue
            idx = []
            for tok in line.split()[1:]:
                parts = tok.split("/")
                vi = int(parts[0])
                ti = int(parts[1]) if len(parts) > 1 and parts[1] else 0
                idx.append((vi, ti))
            for i in range(1, len(idx) - 1):  # fan triangulation
                yield (idx[0], idx[i], idx[i + 1])


def texture_of(obj_path, mtllib):
    if not mtllib:
        return None
    mtl = os.path.join(os.path.dirname(obj_path), mtllib)
    if not os.path.exists(mtl):
        return None
    for line in open(mtl):
        if line.strip().startswith("map_Kd"):
            p = os.path.join(os.path.dirname(obj_path), line.split(None, 1)[1].strip())
            return p if os.path.exists(p) else None
    return None


def main():
    src, dst = sys.argv[1], sys.argv[2]
    grid = float(sys.argv[sys.argv.index("--grid") + 1]) if "--grid" in sys.argv else 0.0
    v, vt, mtllib = load_obj(src)
    tex = None if "--no-texture" in sys.argv else texture_of(src, mtllib)
    has_uv = tex is not None and len(vt) > 0
    n = len(v) // 3
    lo = [min(v[i::3]) for i in range(3)]
    hi = [max(v[i::3]) for i in range(3)]
    centre = [(lo[i] + hi[i]) / 2 for i in range(3)]

    # unique (vertex, uv) pairs, or clustered vertices
    key_of = {}
    pos, uv, ind = array("f"), array("f"), array("I")

    def cluster(vi):
        x, y, z = v[3 * vi], v[3 * vi + 1], v[3 * vi + 2]
        return (int(x // grid), int(y // grid), int(z // grid))

    nt = len(vt) // 2
    for tri in faces(src):
        out = []
        for vi, ti in tri:
            vi = vi - 1 if vi > 0 else n + vi
            ti = (ti - 1 if ti > 0 else nt + ti) if has_uv else 0
            if grid:
                # merge by position; keep texture seams apart (coarse UV)
                uvk = (int(vt[2 * ti] * 512), int(vt[2 * ti + 1] * 512)) if has_uv else 0
                k = (cluster(vi), uvk)
            else:
                k = (vi, ti if has_uv else 0)
            j = key_of.get(k)
            if j is None:
                j = len(key_of)
                key_of[k] = j
                pos.extend(((v[3 * vi] - centre[0]) / 1000, (v[3 * vi + 1] - centre[1]) / 1000,
                            (v[3 * vi + 2] - centre[2]) / 1000))
                if has_uv:
                    uv.extend((vt[2 * ti], 1.0 - vt[2 * ti + 1]))
            out.append(j)
        if out[0] != out[1] and out[1] != out[2] and out[0] != out[2]:
            ind.extend(out)

    nv = len(pos) // 3
    pmin = [min(pos[i::3]) for i in range(3)]
    pmax = [max(pos[i::3]) for i in range(3)]
    bufs = [pos.tobytes(), ind.tobytes()]
    if has_uv:
        bufs.append(uv.tobytes())
    if tex:
        bufs.append(open(tex, "rb").read())
    views, offset, blob = [], 0, b""
    for b in bufs:
        pad = (-len(blob)) % 4
        blob += b"\0" * pad
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(b)})
        blob += b
    blob += b"\0" * ((-len(blob)) % 4)
    accessors = [
        {"bufferView": 0, "componentType": 5126, "count": nv, "type": "VEC3", "min": pmin, "max": pmax},
        {"bufferView": 1, "componentType": 5125, "count": len(ind), "type": "SCALAR"},
    ]
    attrs = {"POSITION": 0}
    if has_uv:
        accessors.append({"bufferView": 2, "componentType": 5126, "count": nv, "type": "VEC2"})
        attrs["TEXCOORD_0"] = 2
    gltf = {
        "asset": {"version": "2.0", "generator": "cascade-rs tools/obj2glb.py"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": os.path.splitext(os.path.basename(src))[0],
                   "translation": [c / 1000 for c in centre]}],
        "meshes": [{"primitives": [{"attributes": attrs, "indices": 1, "material": 0}]}],
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{"byteLength": len(blob)}],
        "materials": [{"pbrMetallicRoughness": {"metallicFactor": 0.0, "roughnessFactor": 0.8},
                       "doubleSided": True}],
    }
    if tex:
        gltf["images"] = [{"bufferView": len(views) - 1, "mimeType": "image/jpeg"}]
        gltf["textures"] = [{"source": 0}]
        gltf["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"] = {"index": 0}
    else:
        gltf["materials"][0]["pbrMetallicRoughness"]["baseColorFactor"] = [0.62, 0.64, 0.68, 1.0]
    js = json.dumps(gltf, separators=(",", ":")).encode()
    js += b" " * ((-len(js)) % 4)
    with open(dst, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(blob)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        f.write(struct.pack("<II", len(blob), 0x004E4942) + blob)
    print(f"{src} -> {dst}: {nv} vertices, {len(ind) // 3} triangles, "
          f"{'textured' if tex else 'no texture'}, {os.path.getsize(dst) / 1e6:.1f} MB, "
          f"size {[round(pmax[i] - pmin[i], 3) for i in range(3)]} m")


if __name__ == "__main__":
    main()
