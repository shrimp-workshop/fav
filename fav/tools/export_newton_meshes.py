#!/usr/bin/env python3
"""Export articulated Newton R3 meshes from the pinned manufacturer STEP.

Conversion only: cadquery-ocp==8.0.1.1.0, trimesh. Runtime needs neither.
All exported mesh coordinates are metres in ROS x-forward/y-left/z-up axes.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import trimesh
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.BRep import BRep_Builder
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

STEP_SHA256 = "6bd6a51c0579f41165467ff001fb835fc238cb8d30b18ac9dbae15ab96e71b2d"
ROTATION = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
# CAD pivots and push-rod pin, in mm. Positive X after conversion is forward.
GROUPS = {
    "body": ([i for i in range(24) if i not in (0, 1, 2, 3, 4, 20)], [18, 18, 0], 0.402142551),
    "left_jaw": ([2], [-2, 18, 15.63], 0.039286415),
    "right_jaw": ([3], [38, 18, 15.63], 0.032571034),
    "pusher": ([0, 1, 4, 20], [18, 18, 15.5], 0.05),
}

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--scratch", required=True, type=Path)
    args = parser.parse_args()
    if hashlib.sha256(args.step.read_bytes()).hexdigest() != STEP_SHA256:
        raise SystemExit("Unexpected STEP revision. Recheck solid grouping and pivot coordinates.")
    args.output.mkdir(parents=True, exist_ok=True)
    args.scratch.mkdir(parents=True, exist_ok=True)
    reader = STEPControl_Reader()
    reader.ReadFile(str(args.step))
    reader.TransferRoots()
    explorer = TopExp_Explorer(reader.OneShape(), TopAbs_SOLID)
    solids = []
    while explorer.More():
        solids.append(TopoDS.Solid(explorer.Current()))
        explorer.Next()
    if len(solids) != 24:
        raise SystemExit("Unexpected number of CAD solids.")
    manifest = {
        "source_url": "https://cad.bluerobotics.com/NEWTON-GRIPPER-ASM-R3-PUBLIC.zip",
        "step_sha256": STEP_SHA256,
        "units": "metres",
        "cad_to_ros_rotation": ROTATION.tolist(),
        "total_mass_kg": 0.524,
        "mass_note": "Manufacturer total includes cable. Jaw masses use CAD volume and 2700 kg/m3. Pusher 0.05 kg is an estimate. Remaining mass is lumped into body; inertias use uniform CAD volume. These are engineering estimates, not identified dynamics.",
        "parts": {},
    }
    for name, (indices, pivot, mass) in GROUPS.items():
        shape = TopoDS_Compound()
        builder = BRep_Builder()
        builder.MakeCompound(shape)
        for index in indices:
            builder.Add(shape, solids[index])
        BRepMesh_IncrementalMesh(shape, 0.12, False, 0.20, True).Perform()
        raw_path = args.scratch / (name + "-cad.stl")
        writer = StlAPI_Writer()
        if not writer.Write(shape, str(raw_path)):
            raise RuntimeError("STL export failed for " + name)
        mesh = trimesh.load(str(raw_path), force="mesh")
        mesh.vertices = (mesh.vertices - np.array(pivot)) @ ROTATION.T * 0.001
        output = args.output / (name + ".stl")
        mesh.export(str(output))
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props)
        c = props.CentreOfMass()
        com = ROTATION @ (np.array([c.X(), c.Y(), c.Z()]) - pivot) * 0.001
        mat = props.MatrixOfInertia()
        inertia = np.array([[mat.Value(i + 1, j + 1) for j in range(3)] for i in range(3)])
        inertia = ROTATION @ inertia @ ROTATION.T * (mass / props.Mass()) * 1e-6
        manifest["parts"][name] = {
            "solid_indices": indices, "cad_pivot_mm": pivot,
            "mass_kg": mass, "center_of_mass_m": com.tolist(),
            "inertia_kg_m2": inertia.tolist(), "triangles": len(mesh.faces),
            "bounds_m": mesh.bounds.tolist(),
            "sha256": hashlib.sha256(output.read_bytes()).hexdigest(),
        }
    (args.output / "provenance.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps({name: {"triangles": p["triangles"], "mass_kg": p["mass_kg"], "bounds_m": p["bounds_m"]} for name, p in manifest["parts"].items()}))

if __name__ == "__main__":
    main()
