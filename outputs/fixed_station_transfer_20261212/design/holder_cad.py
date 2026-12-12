"""Build the shallow bottle holder from a frozen set of dimensions in mm."""

import argparse
import json
import math
from pathlib import Path


DIMENSIONS = (
    "floor_thickness_mm",
    "seat_diameter_mm",
    "seat_straight_height_mm",
    "mouth_diameter_mm",
    "guide_height_mm",
    "cup_outer_diameter_mm",
    "flange_diameter_mm",
    "flange_thickness_mm",
    "mount_hole_diameter_mm",
    "mount_hole_spacing_mm",
    "minimum_wall_mm",
)


def read_dimensions(path):
    dimensions = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(dimensions, dict):
        raise ValueError("Expected an object of holder dimensions")
    for name in DIMENSIONS:
        value = dimensions.get(name)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"Provide a positive finite measurement or design value: {name}")

    floor = dimensions["floor_thickness_mm"]
    flange = dimensions["flange_thickness_mm"]
    seat = dimensions["seat_diameter_mm"]
    mouth = dimensions["mouth_diameter_mm"]
    cup = dimensions["cup_outer_diameter_mm"]
    wall = dimensions["minimum_wall_mm"]
    hole = dimensions["mount_hole_diameter_mm"]
    spacing = dimensions["mount_hole_spacing_mm"]
    flange_diameter = dimensions["flange_diameter_mm"]

    if mouth <= seat or (cup - mouth) / 2 < wall:
        raise ValueError("The mouth must flare above the seat and retain the minimum cup wall")
    if not wall <= flange <= floor:
        raise ValueError("The flange must be at least one wall thick and below the seat")
    if (spacing - hole - cup) / 2 < wall:
        raise ValueError("Mount holes need the minimum wall between the hole and cup")
    if (flange_diameter - spacing - hole) / 2 < wall:
        raise ValueError("Mount holes need the minimum wall at the flange outer edge")
    return dimensions


def build_holder(dimensions):
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol
    from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt

    flange_radius = dimensions["flange_diameter_mm"] / 2
    cup_radius = dimensions["cup_outer_diameter_mm"] / 2
    mouth_radius = dimensions["mouth_diameter_mm"] / 2
    seat_radius = dimensions["seat_diameter_mm"] / 2
    flange_height = dimensions["flange_thickness_mm"]
    seat_height = dimensions["floor_thickness_mm"]
    guide_start = seat_height + dimensions["seat_straight_height_mm"]
    rim_height = guide_start + dimensions["guide_height_mm"]
    profile = (
        (0, 0),
        (flange_radius, 0),
        (flange_radius, flange_height),
        (cup_radius, flange_height),
        (cup_radius, rim_height),
        (mouth_radius, rim_height),
        (seat_radius, guide_start),
        (seat_radius, seat_height),
        (0, seat_height),
    )
    outline = BRepBuilderAPI_MakePolygon()
    for radius, height in profile:
        outline.Add(gp_Pnt(radius, 0, height))
    outline.Close()
    section = BRepBuilderAPI_MakeFace(outline.Wire()).Face()
    vertical = gp_Dir(0, 0, 1)
    axis = gp_Ax1(gp_Pnt(0, 0, 0), vertical)
    holder = BRepPrimAPI_MakeRevol(section, axis).Shape()

    half_spacing = dimensions["mount_hole_spacing_mm"] / 2
    hole_radius = dimensions["mount_hole_diameter_mm"] / 2
    for hole_x in (-half_spacing, half_spacing):
        drill_axis = gp_Ax2(gp_Pnt(hole_x, 0, -1), vertical)
        drill = BRepPrimAPI_MakeCylinder(drill_axis, hole_radius, flange_height + 2)
        cut = BRepAlgoAPI_Cut(holder, drill.Shape())
        if not cut.IsDone():
            raise ValueError("Mount hole cut failed")
        holder = cut.Shape()

    if not BRepCheck_Analyzer(holder).IsValid():
        raise ValueError("Generated holder is not a valid CAD shape")
    return holder


def write_step(shape, path):
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer

    writer = STEPControl_Writer()
    if writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone:
        raise ValueError("STEP shape transfer failed")
    if writer.Write(str(path)) != IFSelect_RetDone:
        raise ValueError(f"STEP write failed: {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parameters", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        dimensions = read_dimensions(args.parameters)
        write_step(build_holder(dimensions), args.output)
    except (ImportError, OSError, ValueError, RuntimeError) as error:
        parser.exit(2, f"{error}\n")


if __name__ == "__main__":
    main()
