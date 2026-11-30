"""Exercise the release transaction in a temporary directory."""
import hashlib
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import rollout


class RolloutTest(unittest.TestCase):
    def test_install_rollback_recovery_and_drift(self):
        with tempfile.TemporaryDirectory() as directory:
            package = Path(directory) / "package"
            root = Path(directory) / "root"
            for path in (package / "original", package / "candidate", root):
                path.mkdir(parents=True)
            manifest = {"files": []}
            for name in ("planner", "profile", "catalog"):
                entry = {"target": "/" + name}
                for version in ("original", "candidate"):
                    payload = (name + version).encode()
                    entry[version] = f"{version}/{name}"
                    (package / entry[version]).write_bytes(payload)
                    entry[version + "_sha256"] = hashlib.sha256(payload).hexdigest()
                (root / name).write_bytes((package / entry["original"]).read_bytes())
                manifest["files"].append(entry)

            def verify(version):
                for entry in manifest["files"]:
                    installed = root / entry["target"].lstrip("/")
                    self.assertEqual(installed.read_bytes(), (package / entry[version]).read_bytes())

            def reject():
                raise ValueError("injected post-install failure")

            with patch.object(rollout, "PACKAGE", package):
                for action, version in (("install", "candidate"), ("install", "candidate"),
                                        ("rollback", "original"), ("rollback", "original")):
                    rollout.transact(manifest, action, root)
                    verify(version)
                with self.assertRaisesRegex(ValueError, "injected"):
                    rollout.transact(manifest, "install", root, reject)
                verify("original")
                for entry in manifest["files"][:-1]:
                    (root / entry["target"].lstrip("/")).write_bytes((package / entry["candidate"]).read_bytes())
                rollout.transact(manifest, "install", root)
                verify("candidate")
                (root / "profile").write_bytes(b"independently changed")
                with self.assertRaisesRegex(RuntimeError, "Installed file changed"):
                    rollout.transact(manifest, "rollback", root)
                self.assertEqual((root / "profile").read_bytes(), b"independently changed")


if __name__ == "__main__":
    unittest.main()
