"""Model pushes may update only the model release while the mission is airborne."""
import argparse
import json
from pathlib import Path
import runpy
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[2]
demo = runpy.run_path(str(ROOT / "demo"))


class ModelUpgradeTest(unittest.TestCase):
    def test_model_push_and_rollback_do_not_upgrade_the_mission_release(self):
        def render(*args):
            return subprocess.check_output(args, text=True).strip()

        reconcile = demo["reconcile_release"]
        mission, models = demo["RELEASE"], demo["MODEL_RELEASE"]
        charts = {mission: demo["CHART"], models: demo["MODEL_CHART"]}
        images = {role: "example.org/" + role + "@sha256:" + "a"*64 for role in demo["ROLES"]}
        old = {"image": "example.org/old@sha256:" + "b"*64, "sha256": "c"*64}
        new = {"image": "example.org/new@sha256:" + "d"*64, "sha256": "e"*64}
        with TemporaryDirectory() as folder:
            values = Path(folder) / "values.json"
            flags = ["-f", str(values)]
            for previous, proposed in [(old, new), (new, old)]:
                with self.subTest(previous=previous, proposed=proposed):
                    values.write_text(json.dumps({"images": images, "survey": {"externalModel": previous}}))
                    applied = {name: render("helm", "template", name, chart, "-n", "test", *flags)
                               for name, chart in charts.items()}

                    def read(*args):
                        if args[:3] == ("helm", "get", "manifest"):
                            return applied[args[3]]
                        return render(*args)

                    upgrade = Mock()
                    guard = Mock(side_effect=ValueError("airborne"))
                    wanted = {"images": images, "survey": {"externalModel": proposed}}
                    values.write_text(json.dumps(wanted))
                    with patch.dict(reconcile.__globals__, read=read, command=upgrade,
                                    release_info=lambda *_: {"status": "deployed", "revision": "1"}, guard_replacement=guard):
                        for name, chart in charts.items():
                            reconcile("test", name, chart, flags)
                        guard.assert_not_called()
                        upgrade.assert_called_once()
                        self.assertEqual(upgrade.call_args.args[:4], ("helm", "upgrade", "--install", models))
                        wanted["domains"] = {"mission": 64}
                        values.write_text(json.dumps(wanted))
                        with self.assertRaisesRegex(ValueError, "airborne"):
                            reconcile("test", mission, charts[mission], flags)
                        upgrade.assert_called_once()

    def test_model_only_deploy_finishes_on_scored_frame(self):
        deploy = demo["deploy"]
        selection = {"desired": "a" * 64, "stagingJob": "stage-2"}
        model = {"requested": selection["desired"], "staging_job": "stage-2", "state": "active",
                 "active_sha256": selection["desired"]}
        args = argparse.Namespace(namespace="test", images=Path("test-lock.json"), values=None)
        cmd = Mock()
        with patch.dict(deploy.__globals__, check_lock=Mock(), reconcile_release=Mock(side_effect=[([], False), ([], True)]),
                        requested_model=Mock(return_value=selection), wait_for_model_stage=Mock(),
                        check_selection=Mock(), dashboard=Mock(return_value=({"model": 0}, {}, model)), command=cmd):
            deploy(args)
        cmd.assert_not_called()

    def test_first_install_surfaces_model_image_pull_failure(self):
        wait = demo["wait_for_model_stage"]
        expected = {"desired": "a"*64, "stagingJob": "stage-1"}
        pods = {"items": [{"status": {"containerStatuses": [{"state": {
            "waiting": {"reason": "ImagePullBackOff", "message": "manifest unknown"}}}]}}]}
        responses = [json.dumps({"status": {}}), json.dumps(pods)]
        with patch.dict(wait.__globals__, check_selection=Mock(), read=Mock(side_effect=responses)):
            with self.assertRaisesRegex(RuntimeError, "Cannot pull model.*manifest unknown"):
                wait("test", expected)

    def test_superseded_request_fails_instead_of_confirming_another_model(self):
        check = demo["check_selection"]
        live = {"data": {"release.json": json.dumps({"desired": "new", "stagingJob": "new-job"})}}
        with patch.dict(check.__globals__, read=lambda *_: json.dumps(live)):
            with self.assertRaisesRegex(RuntimeError, "selection changed"):
                check("test", {"desired": "old", "stagingJob": "old-job"})


if __name__ == "__main__":
    unittest.main()
