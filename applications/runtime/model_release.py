"""Switch detectors between scored frames after the requested ONNX passes a camera trial."""
import json
import re


class ModelRelease:
    def __init__(self, directory, selection, factory, worker):
        self.directory = directory
        self.selection = selection
        self.factory = factory
        self.worker = worker
        self.detector = None
        self.digest = None
        self.scored_digest = None
        self.requested = None
        self.staging_job = None
        self.pending = None
        self.state = "awaiting_frame"
        self.error = None

    def load(self, path, frame):
        detector = self.factory(path.read_bytes())
        detector.detect(frame)
        return detector

    def frame_scored(self, digest):
        self.scored_digest = digest
        if self.state == "awaiting_score":
            self.state = "active"

    def refresh(self, frame):
        """Only called between inference jobs, so a frame always uses a single detector."""
        try:
            selection = json.loads(self.selection.read_text())
            desired, job = selection["desired"], selection["stagingJob"]
            if not re.fullmatch(r"[a-z0-9][a-z0-9-]*", job):
                raise ValueError("Invalid model staging Job name")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.state, self.error = "unavailable", str(exc)
            return

        if (desired, job) != (self.requested, self.staging_job) or self.state == "unavailable":
            self.requested, self.staging_job = desired, job
            self.state, self.error = "staging", None

        if self.pending:
            if not self.pending.done():
                return
            task, self.pending = self.pending, None
            if self.loading_job == job:
                try:
                    self.detector = task.result()
                    self.digest = desired
                    self.state = "awaiting_score"
                except Exception as exc:
                    self.state, self.error = "rejected", str(exc) or type(exc).__name__
                return

        if self.state in ("staging", "awaiting_frame"):
            path = self.directory / (job + ".onnx")
            if path.is_file():
                if frame is None:
                    self.state = "awaiting_frame"
                else:
                    self.loading_job = job
                    self.pending = self.worker.submit(self.load, path, frame)
                    self.state = "validating"

    def status(self):
        return {"requested": self.requested, "staging_job": self.staging_job, "active_sha256": self.scored_digest,
                "state": self.state, "error": self.error}
