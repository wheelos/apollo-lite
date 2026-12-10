load("@core//runtime:runtime.bzl", "runtime_module")
load(
    "//tools/hardware:defs.bzl",
    "lidar_runtime_inputs",
    "lidar_targets",
)

package(default_visibility = ["//visibility:public"])

runtime_module(
    name = "hardware",
    files = {"//tools/hardware:manifest": "share/hardware/manifest.json"},
)

runtime_module(
    name = "lidar",
    assets = lidar_runtime_inputs("assets"),
    components = lidar_targets(),
    confs = lidar_runtime_inputs("confs"),
    dags = lidar_runtime_inputs("dags"),
    launches = lidar_runtime_inputs("launches"),
)

runtime_module(
    name = "gnss",
    components = ["@hardware.gnss//:libgnss_component.so"],
    confs = [
        "@hardware.gnss//:profile_confs",
        "//tools/hardware:gnss_config",
    ],
    dags = ["@hardware.gnss//:profile_dags"],
    files = {"@hardware.gnss//:default_config": "share/gnss/examples/gnss_conf.pb.txt"},
    launches = ["@hardware.gnss//:profile_launches"],
)

runtime_module(
    name = "vehicle",
    components = ["@hardware.vehicle//:component"],
    confs = [
        "@hardware.vehicle//:profile_confs",
        "//tools/hardware:vehicle_config",
    ],
    dags = ["@hardware.vehicle//:profile_dags"],
    files = {"@hardware.vehicle//:default_config": "share/vehicle/examples/canbus_conf.pb.txt"},
    launches = ["@hardware.vehicle//:profile_launches"],
)

filegroup(
    name = "exported_source_files",
    srcs = glob(["**/*"]),
)
