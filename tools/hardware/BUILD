load("@core//runtime:runtime.bzl", "runtime_archive", "runtime_product")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_python//python:defs.bzl", "py_test")
load(":defs.bzl", "LIDARS", "hardware_manifest", "selected_hardware_components", "selected_hardware_executables", "selected_hardware_modules", "selected_hardware_resources")

package(default_visibility = ["//visibility:public"])

platform(
    name = "linux_x86_64",
    constraint_values = [
        "@platforms//cpu:x86_64",
        "@platforms//os:linux",
    ],
)

COMPONENTS = selected_hardware_components()

CAN_EXECUTABLES = selected_hardware_executables()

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
    modules = selected_hardware_modules() + ["@wheelos_common//modules/common/util:proj"],
)

runtime_archive(
    name = "runtime_archive",
    runtime = ":runtime",
)

filegroup(
    name = "runtime_manifest",
    srcs = [":runtime"],
    output_group = "manifest",
)

py_test(
    name = "runtime_manifest_test",
    size = "small",
    srcs = ["runtime_manifest_test.py"],
    args = [
        "$(location :runtime_manifest)",
        "$(location :manifest)",
        "$(location @hardware.vehicle//:flag_config)",
    ],
    data = [
        ":manifest",
        ":runtime_manifest",
        "@hardware.vehicle//:flag_config",
    ],
    legacy_create_init = 0,
)

pkg_tar(
    name = "package",
    extension = "tar.gz",
    package_file_name = "install.tar.gz",
    deps = [":runtime_archive"],
)

test_suite(
    name = "tests",
    tests = [
        ":runtime_manifest_test",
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
