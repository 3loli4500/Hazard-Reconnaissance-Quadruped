"""Where every file of a world lives inside the hrq_worlds folder.

A world's name is enough to find all its files, so worlds live side by side and no tool holds a
file name of its own (SYS-MOD-12, D-049). No ROS imports.
"""

from dataclasses import dataclass
import os

# Meshes of the mines and other objects. Every world uses the same ones.
OBJECTS_MODEL = 'hrq_objects'


@dataclass(frozen=True)
class WorldFiles:
    """The files and Gazebo model names of one world.

    Attributes:
        root: the hrq_worlds folder, source or installed.
        world: the world's name, as in `world:=<name>`.
    """

    root: str
    world: str

    def relative(self, path: str) -> str:
        """Return a path without the hrq_worlds folder, for messages."""
        return os.path.relpath(path, self.root)

    def model_dir(self, model: str) -> str:
        """Return the folder of a Gazebo model."""
        return os.path.join(self.root, 'models', model)

    @property
    def sdf(self) -> str:
        """Return the Gazebo world file."""
        return os.path.join(self.root, 'worlds', f'{self.world}.sdf')

    @property
    def catalogue(self) -> str:
        """Return the catalogue entry that hrq_bringup reads: world file and spawn point."""
        return os.path.join(self.root, 'config', 'worlds', f'{self.world}.yaml')

    @property
    def layout_dir(self) -> str:
        """Return the folder with this world's hazards, zones and test route."""
        return os.path.join(self.root, 'config', 'worlds', self.world)

    @property
    def hazards(self) -> str:
        """Return the file with the true positions of the hazards and distractors."""
        return os.path.join(self.layout_dir, 'hazards.yaml')

    @property
    def zones(self) -> str:
        """Return the file with the terrain zones, the embankment and the rock scatter."""
        return os.path.join(self.layout_dir, 'zones.yaml')

    @property
    def route(self) -> str:
        """Return the test route file."""
        return os.path.join(self.layout_dir, 'test_route.yaml')

    @property
    def terrain_model(self) -> str:
        """Return the name of the ground model; the same as the world's."""
        return self.world

    @property
    def rocks_model(self) -> str:
        """Return the name of the model with the scattered rocks."""
        return f'{self.world}_rocks'

    @property
    def embankment_model(self) -> str:
        """Return the name of the embankment model."""
        return f'{self.world}_embankment'
