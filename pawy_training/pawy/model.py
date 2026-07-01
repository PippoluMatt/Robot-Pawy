"""Build the MuJoCo model used by the training environment."""

from __future__ import annotations

import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from pawy.contracts import ACTION_HIGH, ACTION_LOW, ACTION_NAMES


def default_description_root() -> Path:
    return Path(__file__).resolve().parents[2] / "src" / "pawy_description"


def default_xacro_path() -> Path:
    return default_description_root() / "urdf" / "main.urdf.xacro"


def build_mujoco_model(
    *,
    xacro_path: str | Path | None = None,
    output_path: str | Path = "build/pawy_mujoco.xml",
    description_root: str | Path | None = None,
) -> Path:
    """Generate a MuJoCo MJCF model from the xacro source description."""
    xacro_path = Path(xacro_path) if xacro_path is not None else default_xacro_path()
    output_path = Path(output_path)
    description_root = (
        Path(description_root) if description_root is not None else xacro_path.parents[1]
    )

    xacro_executable = shutil.which("xacro")
    if xacro_executable is None:
        raise RuntimeError("xacro CLI is required to build the MuJoCo model")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="pawy_model_") as temp_dir_name:
        temp_dir = Path(temp_dir_name)
        local_xacro = temp_dir / xacro_path.name
        flat_urdf = temp_dir / "pawy_flat.urdf"
        mujoco_urdf = temp_dir / "pawy_mujoco.urdf"
        compiled_mjcf = temp_dir / "pawy_compiled.xml"

        _write_local_xacro(xacro_path, local_xacro, description_root)
        subprocess.run(
            [xacro_executable, str(local_xacro), "-o", str(flat_urdf)],
            check=True,
            capture_output=True,
            text=True,
        )
        _write_mujoco_urdf(flat_urdf, mujoco_urdf)
        _compile_urdf_to_mjcf(mujoco_urdf, compiled_mjcf)
        _write_training_mjcf(compiled_mjcf, output_path)

    return output_path


def _write_local_xacro(xacro_path: Path, output_path: Path, description_root: Path) -> None:
    text = xacro_path.read_text()
    text = text.replace("$(find pawy_description)", description_root.as_posix())
    output_path.write_text(text)


def _write_mujoco_urdf(flat_urdf_path: Path, output_path: Path) -> None:
    tree = ET.parse(flat_urdf_path)
    root = tree.getroot()
    if root.find("./joint[@name='floating_base']") is None:
        root.insert(0, ET.Element("link", {"name": "world"}))
        joint = ET.Element("joint", {"name": "floating_base", "type": "floating"})
        ET.SubElement(joint, "parent", {"link": "world"})
        ET.SubElement(joint, "child", {"link": "base_footprint"})
        root.insert(1, joint)
    ET.indent(tree, space="  ")
    tree.write(output_path, encoding="unicode")


def _compile_urdf_to_mjcf(urdf_path: Path, output_path: Path) -> None:
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(urdf_path))
    mujoco.mj_saveLastXML(str(output_path), model)


def _write_training_mjcf(compiled_mjcf_path: Path, output_path: Path) -> None:
    tree = ET.parse(compiled_mjcf_path)
    root = tree.getroot()

    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.set("timestep", "0.002")

    worldbody = root.find("worldbody")
    if worldbody is None:
        raise RuntimeError("Compiled MuJoCo model does not contain a worldbody")

    if worldbody.find("./geom[@name='ground']") is None:
        ET.SubElement(
            worldbody,
            "geom",
            {
                "name": "ground",
                "type": "plane",
                "size": "5 5 0.05",
                "condim": "3",
                "friction": "0.9 0.1 0.1",
                "rgba": "0.45 0.48 0.5 1",
            },
        )

    actuator = root.find("actuator")
    if actuator is None:
        actuator = ET.SubElement(root, "actuator")
    for child in list(actuator):
        actuator.remove(child)

    actuator_specs = (
        ("position", ACTION_NAMES[0], "left_hip_joint", 20.0, 0.5, ACTION_LOW[0], ACTION_HIGH[0]),
        ("position", ACTION_NAMES[1], "left_knee_joint", 20.0, 0.5, ACTION_LOW[1], ACTION_HIGH[1]),
        ("velocity", ACTION_NAMES[2], "left_wheel_joint", None, 1.0, ACTION_LOW[2], ACTION_HIGH[2]),
        ("position", ACTION_NAMES[3], "right_hip_joint", 20.0, 0.5, ACTION_LOW[3], ACTION_HIGH[3]),
        ("position", ACTION_NAMES[4], "right_knee_joint", 20.0, 0.5, ACTION_LOW[4], ACTION_HIGH[4]),
        (
            "velocity",
            ACTION_NAMES[5],
            "right_wheel_joint",
            None,
            1.0,
            ACTION_LOW[5],
            ACTION_HIGH[5],
        ),
    )
    for actuator_type, name, joint, kp, kv, low, high in actuator_specs:
        attributes = {
            "name": name,
            "joint": joint,
            "kv": f"{kv:g}",
            "ctrlrange": f"{low:g} {high:g}",
            "ctrllimited": "true",
        }
        if kp is not None:
            attributes["kp"] = f"{kp:g}"
        ET.SubElement(actuator, actuator_type, attributes)

    ET.indent(tree, space="  ")
    tree.write(output_path, encoding="unicode")
