load("@core//runtime:product.bzl", "runtime_product")
load("@core//runtime:runtime.bzl", "runtime_resources")
load(":defs.bzl", "LIDARS", "VEHICLES", "hardware_manifest", "selected_hardware_components", "selected_hardware_executables", "selected_hardware_resources")

package(default_visibility = ["//visibility:public"])

alias(
    name = "run",
    actual = ":runtime_run",
)

platform(
    name = "linux_x86_64",
    constraint_values = [
        "@platforms//cpu:x86_64",
        "@platforms//os:linux",
    ],
)

COMPONENTS = selected_hardware_components()

CAN_EXECUTABLES = selected_hardware_executables()

[
    runtime_resources(
        name = "lidar_" + brand + "_runtime_resources",
        files = ["@hardware.lidar//" + brand + ":runtime_data"],
        module_name = "hardware",
        namespace = "hardware/lidar",
    )
    for brand in LIDARS
]

runtime_resources(
    name = "camera_runtime_resources",
    files = ["@hardware.camera//:runtime_data"],
    module_name = "hardware",
    namespace = "hardware/camera",
)

runtime_resources(
    name = "camera_gst_runtime_resources",
    files = ["@hardware.camera_gst//:runtime_data"],
    module_name = "hardware",
    namespace = "hardware/camera_gst",
)

runtime_resources(
    name = "gnss_runtime_resources",
    files = ["@hardware.gnss//:profile_runtime_data"],
    module_name = "hardware",
    namespace = "hardware/gnss",
)

runtime_resources(
    name = "vehicle_runtime_resources",
    files = ["@hardware.vehicle//:profile_runtime_data"],
    module_name = "hardware",
    namespace = "hardware/vehicle",
)

RUNTIME_RESOURCES = selected_hardware_resources()

hardware_manifest(
    name = "manifest",
    components = COMPONENTS + CAN_EXECUTABLES,
    profile = "@hardware.build//tools/hardware:profile",
    runtime_data = RUNTIME_RESOURCES,
    settings = dict(
        [(
            "@hardware.build//tools/hardware:" + key,
            key,
        ) for key in [
            "camera",
            "canbus",
            "gnss",
            "vehicle",
        ]] +
        [(
            "@hardware.build//tools/hardware:lidar_" + brand,
            "lidar_" + brand,
        ) for brand in LIDARS],
    ),
)

filegroup(
    name = "hardware",
    srcs = [
        ":manifest",
        ":runtime",
    ],
)

filegroup(
    name = "gnss_config",
    srcs = [":manifest"],
    output_group = "gnss_config",
)

filegroup(
    name = "vehicle_config",
    srcs = [":manifest"],
    output_group = "vehicle_config",
)

alias(
    name = "materialize_runtime",
    actual = "@core//runtime:materialize_runtime",
)

test_suite(
    name = "materialize_runtime_test",
    tests = ["@core//runtime:materialize_runtime_test"],
)

runtime_product(
    name = "runtime",
    files = {
        "//products/low_speed/conf:global_flagfile": "conf/global_config/",
        "//products/low_speed/conf:vehicle_config_data": "conf/vehicles/default/",
    },
    modules = ["//tools/hardware/runtime:hardware"],
    package_file_name = "install.tar.gz",
)

alias(
    name = "package_files",
    actual = ":runtime_files",
)

alias(
    name = "package",
    actual = ":runtime_package",
)

alias(
    name = "install_dir",
    actual = ":runtime_install",
)

test_suite(
    name = "tests",
    tests = [
        "@hardware.canbus//can_client:can_client_factory_test",
        "@hardware.gnss//parser:parser_factory_test",
        "@hardware.vehicle//brands:vehicle_selection_test",
    ],
)

filegroup(
    name = "exported_source_files",
    srcs = glob(
        ["**/*"],
        allow_empty = True,
    ) + ["//tools/hardware/runtime:exported_source_files"],
    visibility = ["//visibility:public"],
)
