# SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
"""Resolve optional Tello meshes without importing another robot's physics."""
from hashlib import sha256
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

TIERS = ("high", "medium", "low")
PREFIX = "package://tello_description/"


def origin(item):
    xyz = item.find("origin")
    return tuple(float(n) for k in ("xyz", "rpy") for n in xyz.attrib[k].split())


def select(base, package, detail):
    if detail not in TIERS:
        raise ValueError("choose original, high, medium or low")
    package = package.resolve(strict=True)
    inventory = {}
    for line in (package / "ASSET_SHA256SUMS").read_text().splitlines():
        digest, path = line.split("  ")
        if path in inventory:
            raise ValueError("duplicate model inventory entry")
        inventory[path] = digest

    def load(name):
        path = package / name
        if name not in inventory or ".." in path.parts or path.resolve() != path or package not in path.parents:
            raise ValueError("invalid or unlisted visual asset")
        payload = path.read_bytes()
        if sha256(payload).hexdigest() != inventory[name]:
            raise ValueError("damaged visual asset: " + name)
        return payload

    catalog = json.loads(load("modeling/visual_variants.json"))
    if catalog["schema_version"] != 1:
        raise ValueError("unsupported visual schema")
    key = catalog["lod_tiers"][detail]
    model = ET.fromstring(load(catalog["variants"][key]["urdf"]))
    sim = ET.parse(base).getroot()
    if model.get("name") != "tello" or model.tag != "robot":
        raise ValueError("not a Tello description")
    for tag in ("joint", "link"):
        parts = {item.get("name"): item for item in model.findall(tag)}
        if len(model.findall(tag)) != len(parts) or set(parts) != {el.get("name") for el in sim.findall(tag)}:
            raise ValueError("model frames differ")
        for node in sim.findall(tag):
            other = parts[node.get("name")]
            if tag == "joint":
                if (origin(node) != origin(other) or any(node.find(k).get("link") != other.find(k).get("link")
                                                          for k in ("parent", "child"))):
                    raise ValueError("rotor frame changed")
                continue
            if len(other.findall("visual")) != 1 or origin(node.find("visual")) != origin(other.find("visual")):
                raise ValueError("visual pose changed")
            old = node.find("visual/geometry/mesh")
            new = other.find("visual/geometry/mesh")
            uri = new.attrib["filename"]
            if (not uri.startswith(PREFIX) or Path(uri).name != Path(old.attrib["filename"]).name
                    or old.get("scale") != new.get("scale")):
                raise ValueError("mesh direction, scale or package changed")
            load(uri[len(PREFIX):])
            old.set("filename", uri)
    return ET.tostring(sim, encoding="unicode")


def main(args):
    if len(args) != 1 or args[0] not in TIERS:
        sys.exit("Tello visual_detail must be original, high, medium or low")
    import rospkg
    try:
        package = Path(rospkg.RosPack().get_path("tello_description"))
        print(select(Path(__file__).with_name("tello.urdf"), package, args[0]))
    except rospkg.ResourceNotFound:
        sys.exit("This Tello detail level requires tello_description. Install the model or select original.")
    except (ET.ParseError, KeyError, AttributeError, TypeError, ValueError, OSError) as error:
        sys.exit("Cannot use Tello visual model: " + str(error))


if __name__ == "__main__":
    main(sys.argv[1:])
