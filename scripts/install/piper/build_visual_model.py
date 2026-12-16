"""Pack the pinned AgileX URDF and gripper xacro into one articulated, Z-up GLB for the IK panel."""

import gzip
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import collada
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation


def transform(origin):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix()
    matrix[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
    return matrix


def visual_mesh(path):
    # Retain the DAE split normals and part colors, but batch each link into one draw call.
    parts = []
    for geometry in collada.Collada(str(path)).scene.objects("geometry"):
        for part in geometry.primitives():
            pairs = np.stack([part.vertex_index.ravel(), part.normal_index.ravel()], axis=1)
            unique, faces = np.unique(pairs, axis=0, return_inverse=True)
            color = np.array(part.material.effect.diffuse)
            color[:3] = trimesh.visual.color.srgb_to_linear(color[:3])
            parts.append(
                trimesh.Trimesh(
                    vertices=part.vertex[unique[:, 0]],
                    faces=faces.reshape(-1, 3),
                    vertex_normals=trimesh.unitize(part.normal[unique[:, 1]]),
                    vertex_colors=np.tile(color, (len(unique), 1)),
                    process=False,
                )
            )
    return trimesh.util.concatenate(parts)


def build(root):
    robot = ET.parse(root / "urdf/piper_description.urdf").getroot()
    robot.extend(ET.parse(root / "urdf/piper_with_gripper_description.xacro").getroot())
    scene = trimesh.Scene()
    for joint in robot.findall("joint"):
        name = joint.get("name")
        if name == "gripper":  # virtual joint for the total width, with no geometry
            continue
        parent, child = joint.find("parent").get("link"), joint.find("child").get("link")
        visual = robot.find(f"link[@name='{child}']/visual")
        filename = Path(visual.find("geometry/mesh").get("filename")).name
        mesh = visual_mesh(root / "meshes/dae" / filename)
        mesh.apply_transform(transform(visual.find("origin")))
        # Keep the URDF origin on the parent so motion acts in the local joint frame.
        scene.graph.update(frame_from=parent, frame_to=name, matrix=transform(joint.find("origin")))
        if joint.get("type") == "revolute":
            assert joint.find("axis").get("xyz") == "0 0 1"
        elif joint.get("type") == "prismatic":
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            assert np.allclose(axis * float(joint.find("mimic").get("multiplier")), [0, 0, 0.5])
        scene.add_geometry(mesh, node_name=child, geom_name=child, parent_node_name=name)
    return trimesh.exchange.gltf.export_glb(scene, include_normals=True)


if __name__ == "__main__":
    Path(sys.argv[2]).write_bytes(gzip.compress(build(Path(sys.argv[1])), mtime=0))
