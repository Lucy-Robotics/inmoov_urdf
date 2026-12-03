# Copyright 2025 Lucy Robotics Team
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""Generate URDF with xacro (no Gazebo / ROS nodes). Uses install share when available."""
from pathlib import Path

import pytest

from xacro_helper import run_xacro

_PKG = "inmoov_urdf"


def _package_root() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory(_PKG))
        # An install from before robot_definition.yaml is stale: use the sources.
        if (share / "config" / "robot_definition.yaml").is_file():
            return share
    except Exception:
        pass
    return Path(__file__).resolve().parents[1]


HARDWARE_ENTRY = "inmoov.urdf.xacro"
GAZEBO_ENTRY = "inmoov.gazebo.urdf.xacro"


def _xacro(root: Path, *extra: str, entry: str = HARDWARE_ENTRY):
    urdf = root / "description" / "urdf" / entry
    assert urdf.is_file(), f"missing {urdf}, colcon build {_PKG} to install description/"
    return run_xacro([str(urdf), f"base_path:={root / 'description'}", *extra])


@pytest.fixture
def generated(tmp_path: Path, monkeypatch):
    """Seed active.yaml from the definition and generate the cache, as a launch does."""
    seeding = pytest.importorskip("lucy_config_generator.seeding")
    ensure = pytest.importorskip("lucy_config_generator.ensure")
    monkeypatch.setenv("LUCY_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("LUCY_CACHE_DIR", str(tmp_path / "cache"))
    monkeypatch.delenv("LUCY_CONFIG_DIR", raising=False)
    root = _package_root()
    config_dir = seeding.prepare_config_dir(_PKG, root)
    # Generating runs xacro too: skip, like run_xacro, when it is not installed.
    run_xacro(["--version"])
    return root, ensure.ensure_generated(config_dir, root)


@pytest.mark.parametrize("entry", [HARDWARE_ENTRY, GAZEBO_ENTRY])
def test_xacro_bare_entry_needs_no_generated_files(entry):
    r = _xacro(_package_root(), entry=entry)
    assert r.returncode == 0, r.stderr + r.stdout
    assert "<robot" in r.stdout
    assert "<ros2_control" not in r.stdout


def test_only_the_gazebo_entry_pins_a_heavy_stand_to_the_world():
    hardware = _xacro(_package_root()).stdout
    gazebo = _xacro(_package_root(), entry=GAZEBO_ENTRY).stdout
    assert "world_to_base_node" in gazebo
    assert 'mass value="10000"' in gazebo
    assert "world_to_base_node" not in hardware
    assert 'mass value="10000"' not in hardware


def test_xacro_real_mode(generated):
    root, files = generated
    r = _xacro(
        root,
        f"ros2_control_dir:={files.ros2_control_dir}",
        f"ros2_control_file:={files.ros2_control_xacro.name}",
        f"controller_config:={files.controllers_yaml}",
        "use_mock_hardware:=true",
    )
    assert r.returncode == 0, r.stderr + r.stdout
    assert "LucySystemHardware" in r.stdout
    assert "gz_ros2_control" not in r.stdout


def test_xacro_gazebo_mode(generated):
    root, files = generated
    r = _xacro(
        root,
        f"ros2_control_dir:={files.ros2_control_dir}",
        f"controller_config:={files.controllers_yaml}",
        entry=GAZEBO_ENTRY,
    )
    assert r.returncode == 0, r.stderr + r.stdout
    assert "GazeboSimSystem" in r.stdout
    assert "LucySystemHardware" not in r.stdout
