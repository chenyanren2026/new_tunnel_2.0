"""Stage patched source copies and an opt-in infantry configuration."""
import argparse
from pathlib import Path
import shutil
import subprocess

import yaml

HERE = Path(__file__).resolve().parent


def prepare(root, dest):
    for name in ("navATRM", "reATRM"):
        subprocess.run(["git", "apply", "--check", HERE / f"{name}.patch"],
                       cwd=root / name, check=True)
    dest.mkdir(parents=True, exist_ok=False)
    nav = dest / "navATRM" / "src"
    re = dest / "reATRM" / "src"
    for pkg in ("autopilot_server", "pb2025_nav_bringup"):
        shutil.copytree(root / "navATRM" / "src" / pkg, nav / pkg)
    shutil.copytree(root / "reATRM" / "src", re, ignore=shutil.ignore_patterns(".git"))
    for name in ("navATRM", "reATRM"):
        subprocess.run(["git", "apply", HERE / f"{name}.patch"], cwd=dest / name, check=True)

    # Keep the stock profile available. Derive both endpoints from the real launch YAML.
    server = yaml.safe_load((nav / "pb2025_nav_bringup/config/reality/nav2_params.yaml")
                            .read_text())["autopilot_server"]["ros__parameters"]
    config = re / "bringup/config"
    infantry = yaml.safe_load((config / "dual-infantry.yaml").read_text())
    components = infantry["rmcs_executor"]["ros__parameters"]["components"]
    if any("AutoPilotComponent" in component for component in components):
        raise ValueError("Infantry already has a pilot receiver, review the integration")
    components.append("autopilot::AutoPilotComponent -> auto_pilot_component")
    infantry["chassis_controller"]["ros__parameters"]["easynav_chassis"] = True
    infantry["auto_pilot_component"] = {"ros__parameters": {
        "state_data_update_cycles": 3,
        "state_data_sending_host": server["state_data_receiving_host"],
        "state_data_sending_port": server["state_data_receiving_port"],
        "pilot_data_receiving_host": server["pilot_data_sending_host"],
        "pilot_data_receiving_port": server["pilot_data_sending_port"],
    }}
    (config / "tunnel-easynav.yaml").write_text(yaml.safe_dump(infantry, sort_keys=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dest", type=Path, help="new directory outside the source trees")
    parser.add_argument("--root", type=Path, default=Path.home() / "workspace_tunnel")
    args = parser.parse_args()
    prepare(args.root.resolve(), args.dest.resolve())
