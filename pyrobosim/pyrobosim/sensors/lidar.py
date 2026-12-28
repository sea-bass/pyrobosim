"""Lidar sensor simulation."""

import time
from typing import Any, Iterable

import numpy as np
from shapely import difference, distance, intersection, linestrings
from shapely.geometry import LineString, Point
from shapely.ops import unary_union

from .types import Sensor


class Lidar2D(Sensor):
    """
    Implements a simulated 2D lidar sensor.
    """

    plugin_name = "lidar"  # Needed to register plugin.

    def __init__(
        self,
        *,
        update_rate_s: float,
        angle_units: str,
        min_angle: float,
        max_angle: float,
        angular_resolution: float,
        max_range_m: float,
    ) -> None:
        """
        Constructs a 2D lidar sensor instance.

        :param update_rate_s: The sensor thread update rate, in seconds.
        :param angle_units: The units to use for the angle limits and resolutions.
            Must be either "degrees" or "radians".
        :param min_angle: The minimum scan angle, in the specified units.
        :param max_angle: The maximum scan angle, in the specified units.
        :param angular_resolution: The angular resolution, in the specified units.
        :param max_range_m: The maximum range of each lidar beam, in meters.
        """
        super().__init__()
        self.update_rate_s = update_rate_s
        self.angle_units = angle_units
        self.min_angle = min_angle
        self.max_angle = max_angle
        self.angular_resolution = angular_resolution
        self.max_range_m = max_range_m

        if self.angle_units not in ("degrees", "radians"):
            raise ValueError("Must specify angle units of 'degrees' or 'radians'.")
        units_scaling = 1.0 if angle_units == "radians" else np.pi / 180

        # The beams start at the minimum angle and never go past the maximum angle.
        # The small tolerance keeps the last beam when the resolution divides the range.
        self.num_beams = (
            int(np.floor((max_angle - min_angle) / angular_resolution + 1e-9)) + 1
        )
        self.angles = (
            min_angle + angular_resolution * np.arange(self.num_beams)
        ) * units_scaling
        self.ranges = np.array([])
        self.lidar_lines: list[LineString] = []
        self.lidar_coords: list[np.ndarray] = []

    def update(self) -> None:
        """Performs the lidar calculation."""
        if (self.robot is None) or (self.robot.world is None):
            return
        world = self.robot.world

        pose = self.robot.get_pose()
        origin = np.array([pose.x, pose.y])
        beam_angles = self.angles + pose.get_yaw()
        directions = np.column_stack([np.cos(beam_angles), np.sin(beam_angles)])
        max_range_points = origin + self.max_range_m * directions
        beams = linestrings(
            np.stack(
                [np.broadcast_to(origin, max_range_points.shape), max_range_points],
                axis=1,
            )
        )

        # Each range is the distance to the closest obstacle along its beam.
        blocked_beams = [difference(beams, world.total_external_polygon)]
        other_robot_polygons = [r.polygon for r in world.robots if r is not self.robot]
        if len(other_robot_polygons) > 0:
            blocked_beams.append(intersection(beams, unary_union(other_robot_polygons)))
        ranges = np.full(self.num_beams, self.max_range_m)
        for blocked in blocked_beams:
            # Beams that are not blocked have a distance of NaN, which is ignored.
            ranges = np.fmin(ranges, distance(Point(origin), blocked))

        coords = np.stack(
            [
                np.broadcast_to(origin, max_range_points.shape),
                origin + ranges[:, np.newaxis] * directions,
            ],
            axis=1,
        )[ranges > 0.0]
        self.ranges = ranges
        self.lidar_lines = list(linestrings(coords))
        self.lidar_coords = list(coords)

    def thread_function(self) -> None:
        """
        Defines the sensor update function to run in a background thread.
        """
        if self.robot is None:
            return

        while self.is_active:
            t_start = time.time()
            self.update()
            t_end = time.time()
            time.sleep(max(0.0, self.update_rate_s - (t_end - t_start)))

    def get_measurement(self) -> np.ndarray:
        """
        Gets the latest sensor measurement.

        :return: An array of ranges, in meters, corresponding to the `angles` attribute.
            Beams that do not hit anything have a range of `max_range_m`.
            The array is empty if the sensor has not been updated yet.
        """
        return self.ranges.copy()

    def get_display_coords(self) -> Iterable[Iterable[tuple[float, float]]]:
        """
        Returns the coordinates of the lidar rays to currently display.

        :return: The list of lidar ray segments, each a sequence of (x, y) points.
        """
        return self.lidar_coords if self.is_active else []

    def to_dict(self) -> dict[str, Any]:
        """
        Serializes the sensor to a dictionary.

        :return: A dictionary containing the sensor information.
        """
        return {
            "type": self.plugin_name,
            "update_rate_s": self.update_rate_s,
            "angle_units": self.angle_units,
            "min_angle": self.min_angle,
            "max_angle": self.max_angle,
            "angular_resolution": self.angular_resolution,
            "max_range_m": self.max_range_m,
        }
