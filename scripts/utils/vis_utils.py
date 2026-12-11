"""RViz visualization helpers of the grasp pipeline."""

import os

from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker, MarkerArray


def object_mesh_path(label: str) -> str:
    """Visual mesh of an object, in millimeters: <OBJ_DATA_DIR>/models/<label>/<label>.obj (the planning scene's models)."""
    return os.path.join(os.environ["OBJ_DATA_DIR"], "models", label, f"{label}.obj")


def object_mesh_markers(w_h_objs: list[TransformStamped], labels: list[str], stamp, logger=None) -> MarkerArray:
    """Mesh of each object at its pose, preceded by a DELETEALL marker so that publishing it replaces the previous
    objects. Objects without a mesh are skipped (and logged if a logger is given)."""
    markers = MarkerArray()
    markers.markers.append(Marker(action=Marker.DELETEALL))
    for i, (w_h_obj, label) in enumerate(zip(w_h_objs, labels)):
        mesh_path = object_mesh_path(label)
        if not os.path.isfile(mesh_path):
            if logger is not None:
                logger.info(f"No mesh for '{label}' at {mesh_path}: not shown in RViz")
            continue
        m = Marker()
        m.header.frame_id = w_h_obj.header.frame_id
        m.header.stamp = stamp
        m.ns = "scene_objs"
        m.id = i
        m.type = Marker.MESH_RESOURCE
        m.action = Marker.ADD
        m.mesh_resource = f"file://{mesh_path}"
        m.mesh_use_embedded_materials = True  # the .obj's own material/texture, if any
        m.pose.position.x = w_h_obj.transform.translation.x
        m.pose.position.y = w_h_obj.transform.translation.y
        m.pose.position.z = w_h_obj.transform.translation.z
        m.pose.orientation = w_h_obj.transform.rotation
        m.scale.x = m.scale.y = m.scale.z = 0.001  # mesh in millimeters
        m.color.r, m.color.g, m.color.b, m.color.a = 0.6, 0.6, 0.6, 1.0  # used when the mesh has no material
        markers.markers.append(m)
    return markers
