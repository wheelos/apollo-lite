load("@bazel_skylib//rules:common_settings.bzl", "bool_flag", "string_flag")
load("@core//runtime:product.bzl", "runtime_product")
load("@core//runtime:runtime.bzl", "required_runtime_input")

package(default_visibility = ["//visibility:public"])

bool_flag(
    name = "vehicle",
    build_setting_default = False,
)

bool_flag(
    name = "roadlog",
    build_setting_default = False,
)

string_flag(
    name = "sensors",
    build_setting_default = "none",
    values = [
        "none",
        "camera",
        "lidar",
        "combined",
    ],
)

[
    config_setting(
        name = choice,
        flag_values = {":sensors": choice},
    )
    for choice in [
        "camera",
        "lidar",
        "combined",
    ]
]

label_flag(
    name = "vehicle_config",
    build_setting_default = ":configuration_required",
)

label_flag(
    name = "vehicle_parameters",
    build_setting_default = ":configuration_required",
)

label_flag(
    name = "vehicle_flags",
    build_setting_default = ":configuration_required",
)

label_flag(
    name = "cyber_configuration",
    build_setting_default = "@core//cyber:cyber_conf",
)

label_flag(
    name = "camera_config",
    build_setting_default = ":configuration_required",
)

label_flag(
    name = "lidar_config",
    build_setting_default = ":configuration_required",
)

required_runtime_input(
    name = "configuration_required",
    message = "Supply reviewed //tools/system configuration label flags before assembling modules.",
)

config_setting(
    name = "with_vehicle",
    flag_values = {":vehicle": "true"},
)

config_setting(
    name = "with_roadlog",
    flag_values = {":roadlog": "true"},
)

runtime_product(
    name = "runtime",
    cyber_conf = ":cyber_configuration",
    files = select({
        ":combined": {
            "//products/low_speed/launch:combined.launch": "launch/low_speed/combined.launch",
        },
        "//conditions:default": {},
    }),
    modules = select({
        ":with_vehicle": ["//tools/system/modules:vehicle"],
        "//conditions:default": [],
    }) + select({
        ":camera": ["//tools/system/modules:sensors"],
        ":lidar": ["//tools/system/modules:sensors"],
        ":combined": ["//tools/system/modules:sensors"],
        "//conditions:default": [],
    }) + select({
        ":with_roadlog": ["@wheelos_tool_kit//modules/tools/roadlog"],
        "//conditions:default": [],
    }),
    package_file_name = "install.tar.gz",
)

alias(
    name = "run",
    actual = ":runtime_run",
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
