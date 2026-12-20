"""Utilities to export worlds to Gazebo."""

import shutil
import itertools
import pathlib
from shapely.geometry import LineString, Polygon
from shapely.ops import split

from .hallway import Hallway
from .locations import Location
from .objects import Object
from .room import Room
from .types import Entity
from .world import World
from ..utils.general import get_data_folder, replace_special_yaml_tokens

FOUR_SPACES = " " * 4
EIGHT_SPACES = " " * 8
TWELVE_SPACES = " " * 12


class WorldGazeboExporter:
    """Exports world models to Gazebo."""

    def __init__(self, world: World) -> None:
        """
        Creates a new Gazebo exporter from a world.

        :param world: World object to export.
        """
        self.world = world
        self.data_folder = get_data_folder()
        self.default_out_folder = self.data_folder / "worlds"
        self.out_folder = self.default_out_folder
        self.model_include_text = ""

        # Set up template text for string replacement.
        self.template_folder = self.data_folder / "templates"
        self.model_template_text = self.read_template_file("model_template.sdf")
        self.model_config_template_text = self.read_template_file(
            "model_template.config"
        )
        self.link_template_text = self.read_template_file("link_template_polyline.sdf")

    def export(self, out_folder: pathlib.Path | None = None) -> pathlib.Path:
        """
        Exports the world to an SDF file to use with Gazebo, including
        all other necessary models for locations and/or objects.

        Instructions to add to the Gazebo model path and spawn the world
        are printed to the Terminal.

        :param out_folder: The output folder. If not specified, defaults to the PyRoboSim `data/worlds` folder.
        :return: Path to output folder with generated world.
        """
        world_name = self.world.name or "gen_world"

        # Set up text to export
        world_text = self.read_template_file(f"world_template_gazebo.sdf")
        self.model_include_text = ""

        # Define output folder
        out_folder_or_default = (
            pathlib.Path(out_folder)
            if out_folder is not None
            else self.default_out_folder
        )
        out_root = out_folder_or_default.resolve()
        self.out_folder = out_folder_or_default / world_name
        if self.out_folder.resolve().parent != out_root:
            raise ValueError(f"Invalid world name: {world_name!r}")
        if self.out_folder.exists():
            shutil.rmtree(self.out_folder)
        self.out_folder.mkdir(parents=True, exist_ok=True)
        self.include_model_paths = set([self.out_folder])

        # Convert all the world entities for export
        self.create_walls_for_export()
        self.create_locations_and_objects_for_export()

        # Add all the model includes to the world file and write it.
        world_text = world_text.replace("$MODEL_INCLUDES", self.model_include_text)
        world_file_name = (self.out_folder / f"{world_name}.sdf").resolve()
        with world_file_name.open("w") as f:
            f.write(world_text)

        # Print commands for the user to start the world.
        # TODO: We could generate a script to do this instead?
        include_path_str = ":".join(
            [path.as_posix() for path in self.include_model_paths]
        )
        help_string = f"\nWorld file saved to {world_file_name}\n"
        help_string += "Ensure to update your Gazebo model path:\n"
        help_string += f"    export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:{include_path_str}\n"
        help_string += "To start the world, enter:\n"
        help_string += f"    gz sim {world_file_name}\n"
        self.world.logger.info(help_string)

        return self.out_folder

    def create_walls_for_export(self, walls_name: str = "walls") -> None:
        """
        Convert all room / hallway polygons to Gazebo representations.

        This looks at the polygons representing the walls of each entity and
        creates a model with the "polyline" geometry.

        :param walls_name: The name of the Gazebo model containing walls.
        """
        # Build up a list of links representing each wall segment in the world.
        full_links_text = ""
        for obj in itertools.chain(self.world.rooms, self.world.hallways):
            full_links_text += self.create_sdf_link_text(
                self.link_template_text, obj, "walls"
            )

        # Create a model SDF file and tack on the links text created above.
        walls_text = self.model_template_text
        walls_text = walls_text.replace("$NAME", walls_name)
        walls_text = walls_text.replace("$POSE", "0 0 0 0 0 0")
        walls_text = walls_text.replace("$STATIC", "1")
        walls_text = walls_text.replace("$LINKS", full_links_text)
        out_root = self.out_folder.resolve()
        walls_folder = self.out_folder / walls_name
        if not walls_name or walls_folder.resolve().parent != out_root:
            raise ValueError(f"Invalid walls_name: {walls_name!r}")
        if walls_folder.exists():
            shutil.rmtree(walls_folder)
        walls_folder.mkdir(parents=True, exist_ok=True)
        with (walls_folder / "model.sdf").open("w") as f:
            f.write(walls_text)

        # Create a config file.
        config_text = self.model_config_template_text.replace("$NAME", walls_name)
        with (walls_folder / "model.config").open("w") as f:
            f.write(config_text)

        # Now include the walls model in the world file.
        self.model_include_text += FOUR_SPACES + "<include>\n"
        self.model_include_text += EIGHT_SPACES + f"<uri>model://{walls_name}</uri>\n"
        self.model_include_text += FOUR_SPACES + "</include>\n"

    def create_locations_and_objects_for_export(self) -> None:
        """
        Export locations and objects to Gazebo representations.

        For each entity that is exported, we check whether it is created from a
        geometry primitive within PyRoboSim, or it references an existing model mesh.

        If created from a primitive, we export each location/object category to a separate
        Gazebo model created using the "polyline" geometry (extruding the 2D footprint).

        If referencing an existing model mesh, we simply add an <include> tag to that model
        and ensure that we prompt users to add the path to this model to the Gazebo path
        before spawning the world.
        """
        for entity in itertools.chain(self.world.locations, self.world.objects):
            # If the object category does not have meshes, create a new model and extrude a polyline.
            assert isinstance(entity, (Location, Object))
            assert entity.category is not None
            if entity.category_metadata["footprint"]["type"] != "mesh":
                folder = self.out_folder / entity.category
                if not folder.exists():
                    folder.mkdir(parents=True, exist_ok=True)

                    # Create a model SDF file.
                    loc_model_text = self.model_template_text
                    loc_model_text = loc_model_text.replace("$NAME", entity.category)
                    loc_model_text = loc_model_text.replace("$POSE", "0 0 0 0 0 0")
                    loc_link_text = self.create_sdf_link_text(
                        self.link_template_text, entity, "object"
                    )
                    loc_model_text = loc_model_text.replace("$LINKS", loc_link_text)
                    loc_model_text = loc_model_text.replace("$STATIC", "0")
                    with open(
                        self.out_folder / entity.category / "model.sdf", "w"
                    ) as f:
                        f.write(loc_model_text)

                    # Create a config file.
                    config_text = self.model_config_template_text.replace(
                        "$NAME", entity.category
                    )
                    with open(
                        self.out_folder / entity.category / "model.config",
                        "w",
                    ) as f:
                        f.write(config_text)

            # If the entity is based on a Gazebo model, the model can be included as is.
            if entity.category_metadata["footprint"]["type"] == "mesh":
                model_path = replace_special_yaml_tokens(
                    entity.category_metadata["footprint"]["model_path"]
                )
                assert isinstance(model_path, pathlib.Path)
                self.include_model_paths.add(model_path.parent.resolve())
                model_name = model_path.name
            else:
                model_name = entity.category

            # Regardless of the type of entity, add the object instance to the world.
            self.model_include_text += FOUR_SPACES + "<include>\n"
            self.model_include_text += (
                EIGHT_SPACES + f"<uri>model://{model_name}</uri>\n"
            )
            self.model_include_text += EIGHT_SPACES + f"<name>{entity.name}</name>\n"
            pose_str = (
                f"{entity.pose.x} {entity.pose.y} {entity.pose.z} "
                + f"{entity.pose.eul[0]} {entity.pose.eul[1]} {entity.pose.eul[2]}"
            )
            self.model_include_text += EIGHT_SPACES + f"<pose>{pose_str}</pose>\n"
            self.model_include_text += FOUR_SPACES + "</include>\n"

    def create_sdf_link_text(
        self, template_text: str, entity: Entity, entity_type: str
    ) -> str:
        """
        Creates SDF link text from a world entity.

        :param template_text: Link template SDF text to modify.
        :param entity: Entity object (e.g. Room, Hallway, Location, Object)
        :param entity_type: The type of entity, either ``"walls"`` or ``"object"``.
        :return: The modified template SDF text containing the entity model.
        """

        # Check the height
        if entity_type == "walls":
            assert isinstance(entity, (Room, Hallway))
            height = self.world.wall_height
            poly = entity.viz_polygon
        elif entity_type == "object":
            assert isinstance(entity, (Location, Object))
            height = entity.height
            poly = entity.raw_polygon
        else:
            raise Exception(f"Invalid option specified: {entity_type}")

        # Convert everything to a list of non-empty Polygons for consistency
        if isinstance(poly, Polygon):
            pending = [] if poly.is_empty else [poly]
        elif hasattr(poly, "geoms"):
            pending = [
                g for g in poly.geoms if isinstance(g, Polygon) and not g.is_empty
            ]
        else:
            pending = []

        # If a polygon is a closed ring (i.e. has interiors), split it into
        # simple polygons without interiors to work in Gazebo.
        # NOTE: This was done since using full closed polygons causes errors in Gazebo
        polys: list[Polygon] = []
        while pending:
            curr_poly = pending.pop(0)
            num_interiors = len(curr_poly.interiors)
            if num_interiors == 0:
                polys.append(curr_poly)
                continue

            xmin, ymin, xmax, ymax = curr_poly.bounds
            hole_pt = Polygon(curr_poly.interiors[0]).representative_point()
            cut_lines = (
                LineString([(xmin - 1, ymin - 1), (xmax + 1, ymax + 1)]),
                LineString([(xmin - 1, hole_pt.y), (xmax + 1, hole_pt.y)]),
                LineString([(hole_pt.x, ymin - 1), (hole_pt.x, ymax + 1)]),
            )
            new_polys: list[Polygon] = []
            for div_line in cut_lines:
                split_result = split(curr_poly, div_line)
                candidate = [
                    g
                    for g in split_result.geoms
                    if isinstance(g, Polygon) and not g.is_empty
                ]
                remaining = sum(len(p.interiors) for p in candidate)
                if candidate and remaining < num_interiors:
                    new_polys = candidate
                    break

            if new_polys:
                pending = new_polys + pending
            else:
                self.world.logger.warning(
                    f"Could not split closed polygon for {entity.name}; "
                    "exporting exterior ring as-is."
                )
                polys.append(curr_poly)

        # Now create the SDF text for each polygon in the list
        full_text = ""
        color_str = " ".join([str(c) for c in entity.viz_color])
        for i, poly in enumerate(polys):
            link_text = template_text
            link_name = entity.name
            if i > 0:
                link_name += f"_{i}"
            link_text = link_text.replace("$LINK_NAME", link_name)
            link_text = link_text.replace("$HEIGHT", f"{height:.3}")

            # Write all the polygon coordinates to SDF
            wall_points = ""
            for p in poly.exterior.coords:
                wall_points += TWELVE_SPACES + f"<point>{p[0]:.3} {p[1]:.3}</point>\n"
            link_text = link_text.replace("$POINTS", wall_points)

            # Set the wall color
            link_text = link_text.replace("$COLOR", color_str)

            # Add the individual link's text to the full text
            full_text += link_text

        return full_text

    def read_template_file(self, filename: str) -> str:
        """
        Simple wrapper utility to read a file from the template folder.

        :param filename: Filename, relative to the template folder.
        :return: Raw template text.
        """
        fullfile = self.template_folder / filename
        with fullfile.open("r") as f:
            return f.read()
