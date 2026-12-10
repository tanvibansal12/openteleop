"""Export compiled MuJoCo geometry for the browser renderer.

Geometry is taken from the *compiled* MjModel (not the source mesh files) because
MuJoCo recentres/reorients meshes at compile time and folds that into geom_pos /
geom_quat. Rendering from source files would be subtly misaligned.

Descriptor (JSON) + one binary blob:
    blob = [all mesh vertices float32 xyz][all mesh faces uint32 abc]
Face indices are local to each mesh.
"""

from __future__ import annotations

from typing import Any

import mujoco
import numpy as np

_GEOM_TYPES = {
    int(mujoco.mjtGeom.mjGEOM_PLANE): "plane",
    int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
    int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
    int(mujoco.mjtGeom.mjGEOM_ELLIPSOID): "ellipsoid",
    int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
    int(mujoco.mjtGeom.mjGEOM_BOX): "box",
    int(mujoco.mjtGeom.mjGEOM_MESH): "mesh",
}


def _name(m: mujoco.MjModel, obj: mujoco.mjtObj, i: int) -> str:
    return mujoco.mj_id2name(m, obj, i) or ""


def model_descriptor(m: mujoco.MjModel) -> dict[str, Any]:
    bodies = [
        {"id": i, "name": _name(m, mujoco.mjtObj.mjOBJ_BODY, i), "parent": int(m.body_parentid[i])}
        for i in range(m.nbody)
    ]
    geoms = []
    for i in range(m.ngeom):
        t = _GEOM_TYPES.get(int(m.geom_type[i]))
        if t is None:
            continue  # heightfields / SDFs not rendered yet
        mat = int(m.geom_matid[i])
        rgba = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[i]
        geoms.append(
            {
                "id": i,
                "name": _name(m, mujoco.mjtObj.mjOBJ_GEOM, i),
                "body": int(m.geom_bodyid[i]),
                "type": t,
                "size": m.geom_size[i].tolist(),
                "pos": m.geom_pos[i].tolist(),
                "quat": m.geom_quat[i].tolist(),  # (w,x,y,z) relative to body
                "rgba": [float(c) for c in rgba],
                "group": int(m.geom_group[i]),
                "mesh": int(m.geom_dataid[i]) if t == "mesh" else -1,
                "collides": bool(m.geom_contype[i] or m.geom_conaffinity[i]),
            }
        )
    meshes = [
        {
            "id": k,
            "vert_offset": int(m.mesh_vertadr[k]),
            "vert_count": int(m.mesh_vertnum[k]),
            "face_offset": int(m.mesh_faceadr[k]),
            "face_count": int(m.mesh_facenum[k]),
        }
        for k in range(m.nmesh)
    ]
    return {
        "bodies": bodies,
        "geoms": geoms,
        "meshes": meshes,
        "blob": {"vert_floats": int(m.nmeshvert * 3), "face_ints": int(m.nmeshface * 3)},
        "units": "m",
        "up_axis": "+z",
        "quat_order": "wxyz",
    }


def mesh_blob(m: mujoco.MjModel) -> bytes:
    verts = np.ascontiguousarray(m.mesh_vert, dtype="<f4").tobytes()
    faces = np.ascontiguousarray(m.mesh_face, dtype="<u4").tobytes()
    return verts + faces
