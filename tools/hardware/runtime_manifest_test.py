#!/usr/bin/env python3
"""Check profile selections against the Core runtime assembly manifest."""

import json
import sys
import unittest
from pathlib import Path


class RuntimeManifestTest(unittest.TestCase):
    def test_vehicle_flagfile_is_runtime_relative(self):
        flags = Path(sys.argv[3]).read_text().splitlines()
        self.assertIn("--canbus_conf_file=conf/vehicle/canbus_conf.pb.txt", flags)
        self.assertFalse(any(line.startswith("--flagfile=") for line in flags))

    def test_selected_modules_and_resources(self):
        layout = json.loads(Path(sys.argv[1]).read_text())
        selection = json.loads(Path(sys.argv[2]).read_text())
        choices = selection["choices"]
        destinations = {entry[1] for entry in layout["files"]}

        for short_path in selection["runtime_files"]:
            parts = Path(short_path).parts
            module = parts[1].split("+")[0].removeprefix("hardware.")
            if module == "lidar" and ("params" in parts or "correction" in parts):
                destination = f"assets/lidar/{parts[-1]}"
            else:
                category = next(x for x in ("conf", "dag", "launch") if x in parts)
                relative = "/".join(parts[parts.index(category) + 1 :])
                destination = f"{category}/{module}/{relative}"
                if category == "conf" and (
                    (module == "gnss" and relative == "gnss_conf.pb.txt")
                    or (module == "vehicle" and relative == "canbus_conf.pb.txt")
                ):
                    destination = f"share/{module}/examples/{relative}"
            self.assertTrue(
                any(
                    source.endswith("/".join(parts[1:])) and target == destination
                    for source, target in layout["files"]
                ),
                f"selected resource {short_path} missing from {destination}",
            )

        for component in selection["component_files"]:
            self.assertIn(component, destinations)
        self.assertIn("share/hardware/manifest.json", destinations)
        self.assertEqual("gnss" in layout["modules"], choices["gnss"] != "none")
        self.assertEqual("vehicle" in layout["modules"], choices["vehicle"] != "none")
        self.assertEqual(
            "conf/gnss/gnss_conf.pb.txt" in destinations, choices["gnss"] != "none"
        )
        self.assertEqual(
            "share/gnss/examples/gnss_conf.pb.txt" in destinations,
            choices["gnss"] != "none",
        )
        self.assertEqual(
            "conf/vehicle/canbus_conf.pb.txt" in destinations,
            choices["vehicle"] != "none",
        )
        self.assertEqual(
            "share/vehicle/examples/canbus_conf.pb.txt" in destinations,
            choices["vehicle"] != "none",
        )
        self.assertEqual(
            "assets/lidar/AT128P_AngleCalibration.dat" in destinations,
            choices["lidar_hesai"],
        )
        self.assertEqual(
            "assets/lidar/VLP16_calibration.yaml" in destinations,
            choices["lidar_velodyne"],
        )
        self.assertEqual(
            "assets/lidar/Vanjee_720_16_VA.csv" in destinations,
            choices["lidar_vanjeelidar"],
        )
        self.assertEqual(
            "dag/camera/camera.dag" in destinations, choices["camera"] == "camera"
        )
        self.assertEqual(
            "launch/camera/camera_and_video.launch" in destinations,
            choices["camera"] == "camera",
        )
        self.assertEqual(
            "dag/camera_gst/camera_gst.dag" in destinations,
            choices["camera"] == "camera_gst",
        )


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
