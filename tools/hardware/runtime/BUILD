load("@core//runtime:runtime.bzl", "runtime_module")
load(
    "//tools/hardware:defs.bzl",
    "selected_hardware_components",
    "selected_hardware_executables",
    "selected_hardware_resources",
)

package(default_visibility = ["//visibility:public"])

runtime_module(
    name = "hardware",
    components = selected_hardware_components(),
    executables = selected_hardware_executables(),
    files = {
        "//tools/hardware:gnss_config": "conf/hardware/gnss/",
        "//tools/hardware:manifest": "share/hardware/",
        "//tools/hardware:vehicle_config": "conf/hardware/vehicle/",
    },
    resources = selected_hardware_resources("//tools/hardware:"),
)

filegroup(
    name = "exported_source_files",
    srcs = glob(["**/*"]),
    visibility = ["//visibility:public"],
)
