load("@core//runtime:runtime.bzl", "runtime_module")

package(default_visibility = ["//tools/system:__subpackages__"])

runtime_module(
    name = "vehicle",
    components = ["@hardware.vehicle//:component"],
    files = {
        "//tools/system:vehicle_config": "conf/vehicle/canbus_conf.pb.txt",
        "//tools/system:vehicle_parameters": "conf/vehicle/vehicle_param.pb.txt",
        "//tools/system:vehicle_flags": "conf/vehicle/vehicle.conf",
        "//products/low_speed/launch:vehicle.dag": "dag/vehicle/vehicle.dag",
        "//products/low_speed/launch:vehicle.launch": "launch/vehicle/vehicle.launch",
    },
)

runtime_module(
    name = "sensors",
    components = select({
        "//tools/system:camera": ["@hardware.camera//:component"],
        "//tools/system:lidar": ["@hardware.lidar//:hesai"],
        "//tools/system:combined": [
            "@hardware.camera//:component",
            "@hardware.lidar//:hesai",
        ],
        "//conditions:default": [],
    }),
    files = select({
        "//tools/system:camera": {
            "//tools/system:camera_config": "conf/sensors/camera.pb.txt",
            "//products/low_speed/launch:camera.dag": "dag/sensors/camera.dag",
            "//products/low_speed/launch:camera.launch": "launch/sensors/camera.launch",
        },
        "//tools/system:lidar": {
            "//tools/system:lidar_config": "conf/sensors/lidar.pb.txt",
            "//products/low_speed/launch:lidar.dag": "dag/sensors/lidar.dag",
            "//products/low_speed/launch:lidar.launch": "launch/sensors/lidar.launch",
        },
        "//tools/system:combined": {
            "//tools/system:camera_config": "conf/sensors/camera.pb.txt",
            "//tools/system:lidar_config": "conf/sensors/lidar.pb.txt",
            "//products/low_speed/launch:camera.dag": "dag/sensors/camera.dag",
            "//products/low_speed/launch:lidar.dag": "dag/sensors/lidar.dag",
        },
        "//conditions:default": {},
    }),
)
