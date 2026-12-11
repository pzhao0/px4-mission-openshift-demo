"""Exercise model staging, validation and selection at inference frame boundaries."""
import hashlib
import json
import sys
import unittest
from concurrent.futures import Future
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "applications/runtime"))
from model_release import ModelRelease


class ManualWorker:
    """Let the test deliver a newer selection while candidate validation is in flight."""
    def submit(self, function, *args):
        self.future = Future()
        self.run = lambda: function(*args)
        return self.future

    def finish(self):
        try:
            self.future.set_result(self.run())
        except Exception as exc:
            self.future.set_exception(exc)


class Detector:
    def __init__(self, data):
        self.data = data

    def detect(self, frame):
        if self.data == b"incompatible":
            raise ValueError("incompatible output")
        return self.data


class ReleaseTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        self.selection = self.directory / "desired"
        self.revision = 0
        self.worker = ManualWorker()
        self.models = ModelRelease(self.directory, self.selection, Detector, self.worker)

    def activate_stock(self):
        path = self.select(b"A")
        path.write_bytes(b"A")
        self.models.refresh(None)
        self.assertIsNone(self.models.detector)
        self.assertEqual(self.models.state, "awaiting_frame")
        self.models.refresh(1)
        self.worker.finish()
        self.models.refresh(1)
        self.assertIsNone(self.models.status()["active_sha256"])
        self.assertEqual(self.models.detector.detect(2), b"A")
        self.models.frame_scored(self.models.digest)
        self.models.refresh(2)
        self.assertEqual(self.models.state, "active")
        self.assertEqual(self.models.status()["active_sha256"], hashlib.sha256(b"A").hexdigest())

    def select(self, data):
        key = hashlib.sha256(data).hexdigest()
        self.revision += 1
        job = f"stage-{self.revision}"
        self.selection.write_text(json.dumps({"desired": key, "stagingJob": job}))
        return self.directory / (job + ".onnx")

    def test_first_install_requires_valid_model_and_camera_frame(self):
        self.models.refresh(None)
        self.assertIsNone(self.models.detector)
        self.assertEqual(self.models.state, "unavailable")
        self.select(b"incompatible").write_bytes(b"incompatible")
        self.models.refresh(1)
        self.worker.finish()
        self.models.refresh(1)
        self.assertEqual(self.models.state, "rejected")
        self.assertIsNone(self.models.detector)
        self.activate_stock()

    def test_airborne_update_and_rollback_to_external_stock(self):
        self.activate_stock()
        candidate = self.select(b"B")
        self.models.refresh(1)
        self.assertEqual(self.models.state, "staging")
        candidate.write_bytes(b"B")
        self.models.refresh(1)
        self.assertEqual(self.models.detector.detect(2), b"A")
        self.worker.finish()
        self.models.refresh(2)
        self.assertEqual(self.models.detector.detect(3), b"B")
        self.assertEqual(self.models.digest, hashlib.sha256(b"B").hexdigest())
        rollback = self.select(b"A")
        self.models.refresh(3)
        self.assertEqual(self.models.state, "staging")
        self.assertEqual(self.models.detector.detect(3), b"B")
        rollback.write_bytes(b"A")
        self.models.refresh(3)
        self.worker.finish()
        self.models.refresh(3)
        self.assertEqual(self.models.detector.detect(4), b"A")

    def test_failed_camera_trial_keeps_the_scoring_model(self):
        self.activate_stock()
        self.select(b"incompatible").write_bytes(b"incompatible")
        self.models.refresh(1)
        self.worker.finish()
        self.models.refresh(2)
        self.assertEqual(self.models.state, "rejected")
        self.assertEqual(self.models.detector.detect(3), b"A")

    def test_superseded_candidate_never_activates(self):
        self.activate_stock()
        self.select(b"B").write_bytes(b"B")
        self.models.refresh(1)
        self.select(b"C").write_bytes(b"C")
        self.worker.finish()
        self.models.refresh(2)
        self.assertEqual(self.models.detector.detect(3), b"A")
        self.worker.finish()
        self.models.refresh(3)
        self.assertEqual(self.models.detector.detect(4), b"C")


if __name__ == "__main__":
    unittest.main()
