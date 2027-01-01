# SPDX-License-Identifier: LicenseRef-XGC-NonCommercial-1.0
"""The original launch and physics are independent of optional visual files."""
from pathlib import Path
import importlib.util
import hashlib
import json
import tempfile
import unittest
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parents[1]
BASE = HERE / "model/tello.urdf"
SPEC = importlib.util.spec_from_file_location("visual", HERE / "model/visual.py")
V = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(V)


class TestModel(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.location = Path(tmp.name)
        self.doc = ET.parse(BASE)
        self.payload = {}
        for mesh in self.doc.iter("mesh"):
            n = "models/test/meshes/" + Path(mesh.get("filename")).name
            self.payload[n] = b"stub"
            mesh.set("filename", V.PREFIX+n)
        self.payload["modeling/visual_variants.json"] = json.dumps({
            "schema_version": 1, "lod_tiers": {"medium": "lod_medium"},
            "variants": {"lod_medium": {"urdf": "urdf/test.urdf"}}}).encode()
        self.doc.getroot().set("name", "tello")

    def stage(self):
        self.payload['urdf/test.urdf'] = ET.tostring(self.doc.getroot())
        inventory = []
        for path, data in self.payload.items():
            file = self.location / path
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_bytes(data)
            inventory.append(hashlib.sha256(data).hexdigest() + "  " + path)
        (self.location/'ASSET_SHA256SUMS').write_text("\n".join(inventory)+"\n")

    def test_only_filenames_change(self):
        for joint in self.doc.iter("joint"):
            joint.set("type", "fixed")
        self.stage()
        result = ET.fromstring(V.select(BASE, self.location, "medium"))
        orig = ET.parse(BASE).getroot()
        for old, new in zip(orig.iter("mesh"), result.iter("mesh")):
            self.assertTrue(new.get("filename").startswith(V.PREFIX))
            new.set("filename", old.get("filename"))
        self.assertEqual(ET.tostring(orig), ET.tostring(result))

    def test_missing_package_is_an_error(self):
        with self.assertRaises(FileNotFoundError):
            V.select(BASE, self.location/"absent", "medium")

    def test_wrong_axis_pose(self):
        self.doc.find("joint/origin").set("xyz", ".1 .2 .3")
        self.stage()
        with self.assertRaisesRegex(ValueError, "frame changed"):
            V.select(BASE, self.location, "medium")

    def test_wrong_blade(self):
        self.doc.find("link[@name='rotor_0']/visual/geometry/mesh").set("filename", V.PREFIX+"models/test/meshes/tello_prop_cw.stl")
        self.stage()
        with self.assertRaisesRegex(ValueError, "direction"):
            V.select(BASE, self.location, "medium")

    def test_modified_mesh(self):
        self.stage()
        (self.location/"models/test/meshes/tello_body.dae").write_text("changed")
        with self.assertRaisesRegex(ValueError, "damaged"):
            V.select(BASE, self.location, "medium")

    def test_unknown_detail(self):
        with self.assertRaisesRegex(ValueError, "choose"):
            V.select(BASE, self.location, "invalid")

    def test_outside_package(self):
        self.doc.find("link/visual/geometry/mesh").set("filename", V.PREFIX+"../tello_body.dae")
        self.stage()
        with self.assertRaisesRegex(ValueError, "invalid"):
            V.select(BASE, self.location, "medium")


if __name__ == '__main__':
    unittest.main()
