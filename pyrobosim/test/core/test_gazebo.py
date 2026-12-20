#!/usr/bin/env python3

"""Unit tests for world Gazebo exporting utilities."""

import pathlib
import re
import tempfile

import pytest
from shapely.geometry import GeometryCollection, MultiPolygon, Point, Polygon
from shapely.ops import unary_union

from pyrobosim.core import Room, World, WorldGazeboExporter
from pyrobosim.core import gazebo as gazebo_module
from pyrobosim.utils.general import get_data_folder


def test_export_gazebo_default_folder(test_world: World) -> None:
    """Exports a test world to Gazebo using the default folder."""

    exporter = WorldGazeboExporter(test_world)
    world_folder = exporter.export()
    assert world_folder == get_data_folder() / "worlds" / test_world.name


def test_export_gazebo(test_world: World) -> None:
    """Exports a test world to Gazebo using a provided output folder."""
    output_folder = tempfile.mkdtemp()

    exporter = WorldGazeboExporter(test_world)
    world_folder = exporter.export(out_folder=output_folder)
    assert world_folder == pathlib.Path(output_folder) / test_world.name


def _parse_link_polygons(sdf_text: str) -> list[Polygon]:
    """Extracts each exported <link>'s polyline points as a non-empty Polygon."""
    polygons: list[Polygon] = []
    for link_match in re.finditer(r"<link name='[^']+'>(.*?)</link>", sdf_text, re.S):
        block = link_match.group(1)
        geom_match = re.search(r"<polyline>(.*?)</polyline>", block, re.S)
        assert geom_match is not None
        coords = [
            (float(x), float(y))
            for x, y in re.findall(
                r"<point>([^\s<]+)\s+([^\s<]+)</point>", geom_match.group(1)
            )
        ]
        assert len(coords) >= 3
        poly = Polygon(coords)
        assert not poly.is_empty
        polygons.append(poly)
    return polygons


def test_export_gazebo_closed_room(tmp_path: pathlib.Path) -> None:
    """Exports a world with an isolated closed-ring room (no hallways)."""
    world = World(name="closed_room_world")
    room = world.add_room(
        name="isolated_room",
        footprint=[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)],
    )
    assert isinstance(room, Room)
    assert len(room.viz_polygon.interiors) == 1

    exporter = WorldGazeboExporter(world)
    world_folder = exporter.export(out_folder=tmp_path)
    assert world_folder == tmp_path / "closed_room_world"

    walls_sdf = (world_folder / "walls" / "model.sdf").read_text()
    assert "<link name='isolated_room'>" in walls_sdf
    assert "<link name='isolated_room_1'>" in walls_sdf
    exported_polys = _parse_link_polygons(walls_sdf)
    assert len(exported_polys) == 2
    exported_union = unary_union(exported_polys)
    assert exported_union.area == pytest.approx(room.viz_polygon.area, rel=1e-2)
    assert exported_union.symmetric_difference(room.viz_polygon).area < 1e-2
    assert not exported_union.contains(Point(2.0, 2.0))


def test_create_sdf_link_text_multiple_closed_rings() -> None:
    """Splits every closed-ring polygon in a MultiPolygon without skipping any."""
    world = World(name="multi_ring_world")
    room = Room(
        name="multi_ring",
        footprint=[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)],
    )
    ring1 = Polygon(
        [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)],
        holes=[[(1.0, 1.0), (3.0, 1.0), (3.0, 3.0), (1.0, 3.0)]],
    )
    ring2 = Polygon(
        [(5.0, 0.0), (9.0, 0.0), (9.0, 4.0), (5.0, 4.0)],
        holes=[[(6.0, 1.0), (8.0, 1.0), (8.0, 3.0), (6.0, 3.0)]],
    )
    expected = MultiPolygon([ring1, ring2])
    room.viz_polygon = expected

    exporter = WorldGazeboExporter(world)
    sdf_text = exporter.create_sdf_link_text(exporter.link_template_text, room, "walls")

    assert "<link name='multi_ring'>" in sdf_text
    assert "<link name='multi_ring_1'>" in sdf_text
    assert "<link name='multi_ring_2'>" in sdf_text
    assert "<link name='multi_ring_3'>" in sdf_text
    exported_polys = _parse_link_polygons(sdf_text)
    assert len(exported_polys) == 4
    exported_union = unary_union(exported_polys)
    assert exported_union.area == pytest.approx(expected.area, rel=1e-2)
    assert exported_union.symmetric_difference(expected).area < 1e-2
    assert not exported_union.contains(Point(2.0, 2.0))
    assert not exported_union.contains(Point(7.0, 2.0))


def test_create_sdf_link_text_off_diagonal_and_multiple_holes() -> None:
    """Splits polygons with off-diagonal and multiple interior holes cleanly."""
    world = World(name="multi_hole_world")
    room = Room(
        name="multi_hole",
        footprint=[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)],
    )
    expected = Polygon(
        [(0.0, 0.0), (9.0, 0.0), (9.0, 9.0), (0.0, 9.0)],
        holes=[
            [(4.0, 4.0), (6.0, 4.0), (6.0, 6.0), (4.0, 6.0)],
            [(1.0, 6.0), (3.0, 6.0), (3.0, 8.0), (1.0, 8.0)],
        ],
    )
    room.viz_polygon = expected

    exporter = WorldGazeboExporter(world)
    sdf_text = exporter.create_sdf_link_text(exporter.link_template_text, room, "walls")

    exported_polys = _parse_link_polygons(sdf_text)
    assert len(exported_polys) >= 3
    exported_union = unary_union(exported_polys)
    assert exported_union.area == pytest.approx(expected.area, rel=1e-2)
    assert exported_union.symmetric_difference(expected).area < 1e-2
    assert not exported_union.contains(Point(5.0, 5.0))
    assert not exported_union.contains(Point(2.0, 7.0))


def test_create_sdf_link_text_empty_polygon() -> None:
    """Skips empty polygons instead of emitting links without polyline points."""
    world = World(name="empty_poly_world")
    room = Room(
        name="empty_room",
        footprint=[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)],
    )
    room.viz_polygon = Polygon()

    exporter = WorldGazeboExporter(world)
    sdf_text = exporter.create_sdf_link_text(exporter.link_template_text, room, "walls")
    assert sdf_text == ""


def test_create_walls_for_export_custom_name(tmp_path: pathlib.Path) -> None:
    """Uses walls_name consistently and preserves sibling folders when standalone."""
    world = World(name="custom_walls_world")
    world.add_room(
        name="room0",
        footprint=[(0.0, 0.0), (3.0, 0.0), (3.0, 3.0), (0.0, 3.0)],
    )

    sibling_file = tmp_path / "existing_world" / "keep.txt"
    sibling_file.parent.mkdir(parents=True)
    sibling_file.write_text("keep")

    exporter = WorldGazeboExporter(world)
    exporter.out_folder = tmp_path
    exporter.create_walls_for_export(walls_name="custom_walls")

    assert sibling_file.is_file()
    assert (tmp_path / "custom_walls" / "model.sdf").is_file()
    assert (tmp_path / "custom_walls" / "model.config").is_file()
    assert "<uri>model://custom_walls</uri>" in exporter.model_include_text

    for bad_name in ("", ".", "..", "../escape", "nested/walls"):
        with pytest.raises(ValueError, match="Invalid walls_name"):
            exporter.create_walls_for_export(walls_name=bad_name)
    assert sibling_file.is_file()

    for bad_world in ("../escape", "nested/world"):
        world.name = bad_world
        with pytest.raises(ValueError, match="Invalid world name"):
            exporter.export(out_folder=tmp_path)
    assert sibling_file.is_file()


def test_create_sdf_link_text_unsplit_polygon_logs_warning(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """Terminates and logs a warning if splitting cannot reduce polygon interiors."""
    world = World(name="warn_world")
    room = Room(
        name="warn_room",
        footprint=[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)],
    )
    exporter = WorldGazeboExporter(world)
    monkeypatch.setattr(
        gazebo_module, "split", lambda poly, _line: GeometryCollection([poly])
    )
    sdf_text = exporter.create_sdf_link_text(exporter.link_template_text, room, "walls")

    assert "<link name='warn_room'>" in sdf_text
    assert "Could not split closed polygon for warn_room" in caplog.text
