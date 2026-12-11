"""Check the build inputs and the default model selection written by a normal build."""
import hashlib
import json
from pathlib import Path
import runpy
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from build import build as builder

demo = runpy.run_path(str(ROOT / "demo"))


class ModelPackagingTest(unittest.TestCase):
    def test_stock_weights_only_enter_model_context_and_lock(self):
        stock = (ROOT / "models/coco-yolo26n.onnx").read_bytes()
        digest = hashlib.sha256(stock).hexdigest()
        # Only the upstream git checkout and cluster builder are replaced.
        def checkout(*args):
            if "checkout" in args and "--quiet" in args:
                for subdir in ("msg", "msg/versioned", "srv"):
                    (args[2] / subdir).mkdir(parents=True, exist_ok=True)

        def publish(namespace, context, run_id, arguments):
            weights = sorted(p.relative_to(context).as_posix() for p in context.rglob("*.onnx"))
            if context.name == "survey-model":
                self.assertEqual(weights, ["model.onnx"])
                self.assertEqual((context / "model.onnx").read_bytes(), stock)
            else:
                self.assertEqual(weights, [])
            if context.name == "mission":
                self.assertTrue((context / "runtime/survey_detector.py").is_file())
                self.assertIn("onnxruntime==", (context / "install-survey.sh").read_text())
            return f"example.org/{context.name}@sha256:" + "a" * 64

        with TemporaryDirectory() as folder:
            lock = Path(folder) / "images.lock.json"
            with patch.object(builder, "run", side_effect=checkout), patch.object(builder, "build_one", side_effect=publish):
                builder.build("test", lock)
            demo["check_lock"](lock)
            data = json.loads(lock.read_text())
            self.assertEqual(set(data["images"]), demo["ROLES"])
            self.assertEqual(data["survey"]["externalModel"],
                             {"image": "example.org/survey-model@sha256:" + "a"*64, "sha256": digest})


if __name__ == "__main__":
    unittest.main()
