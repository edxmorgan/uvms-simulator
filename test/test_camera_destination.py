import copy
import unittest

from bringup.camera_destination import CameraDestination


def stream(name="Front camera"):
    return {"video_and_stream": {
        "name": name,
        "video_source": {"Local": {"device_path": "/dev/video2"}},
        "stream_information": {
            "endpoints": ["udp://192.168.2.138:5600"],
            "configuration": {"type": "video", "encode": "H264", "width": 1280,
                              "height": 720, "frame_interval": {"numerator": 1, "denominator": 30}},
            "extended_configuration": {"thermal": False, "disable_mavlink": False},
        },
    }}


class CameraDestinationTests(unittest.TestCase):
    def setUp(self):
        self.manager = CameraDestination("http://192.168.2.2:6020")
        self.streams = [stream()]
        self.writes = []
        self.fail_post = False
        self.timeout_after_post = False
        self.manager.local_ip = lambda: "192.168.2.1"
        self.manager.backup = lambda original: "/tmp/test-backup.json"
        self.remembered = None
        self.manager.previous_endpoint = lambda name: self.remembered
        self.manager.remember_endpoint = self.remember_endpoint
        self.manager.request = self.request

    def remember_endpoint(self, name, endpoint):
        self.remembered = endpoint

    def request(self, path, method="GET", payload=None):
        if method == "GET":
            return copy.deepcopy(self.streams)
        self.writes.append((method, copy.deepcopy(payload)))
        if method == "DELETE":
            self.streams = []
        elif method == "POST":
            if self.fail_post:
                self.fail_post = False
                raise RuntimeError("Failed to create stream")
            restored = stream(payload["name"])
            restored["video_and_stream"]["stream_information"] = copy.deepcopy(payload["stream_information"])
            self.streams = [restored]
            if self.timeout_after_post:
                self.timeout_after_post = False
                raise TimeoutError("Reply lost after successful POST")


    def test_receiver_matches_codec(self):
        self.assertIn("rtph264depay", self.manager.receiver_pipeline(stream()))
        unsupported = stream()
        unsupported["video_and_stream"]["stream_information"]["configuration"]["encode"] = "YUYV"
        with self.assertRaises(ValueError):
            self.manager.receiver_pipeline(unsupported)
        with self.assertRaises(RuntimeError):
            self.manager.select([unsupported])

    def test_failed_restart_restores_original(self):
        original = copy.deepcopy(self.streams)
        self.fail_post = True
        with self.assertRaisesRegex(RuntimeError, "recovery copy"):
            self.manager.ensure()
        self.assertEqual(self.streams, original)


if __name__ == "__main__":
    unittest.main()
