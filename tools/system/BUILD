load("@bazel_skylib//rules:common_settings.bzl", "bool_flag", "string_flag")
load("@core//runtime:runtime.bzl", "runtime_archive", "runtime_product")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")

package(default_visibility = ["//visibility:public"])

bool_flag(
    name = "vehicle",
    build_setting_default = False,
)

bool_flag(
    name = "roadlog",
    build_setting_default = False,
)

bool_flag(
    name = "prediction",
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

label_flag(
    name = "prediction_engine",
    build_setting_default = ":configuration_required",
)

label_flag(
    name = "prediction_models",
    build_setting_default = ":configuration_required",
)

filegroup(
    name = "configuration_required",
    srcs = [],
)

config_setting(
    name = "with_vehicle",
    flag_values = {":vehicle": "true"},
)

config_setting(
    name = "with_roadlog",
    flag_values = {":roadlog": "true"},
)

config_setting(
    name = "with_prediction",
    flag_values = {":prediction": "true"},
)

runtime_product(
    name = "runtime",
    cyber_conf = ":cyber_configuration",
    files = select({
        ":combined": {
            "//products/low_speed/launch:combined.launch": "launch/low_speed/combined.launch",
        },
        "//conditions:default": {},
    }) | select({
        ":with_prediction": {
            "//products/low_speed/conf:global_flagfile": "conf/global_flagfile.txt",
            "//products/low_speed/conf:vehicle_config_data": "conf/vehicles/default/vehicle_param.pb.txt",
            "@wheelos_common//modules/common/vehicle_model:vehicle_model_config_data": "conf/vehicles/default/vehicle_model_config.pb.txt",
            ":prediction_engine": "assets/prediction/models/prediction/hivt64.engine",
            ":prediction_models": "assets/prediction/models/",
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
    }) + select({
        ":with_prediction": ["@wheelos_prediction//modules/prediction:prediction"],
        "//conditions:default": [],
    }),
)

runtime_archive(
    name = "runtime_archive",
    runtime = ":runtime",
)

pkg_tar(
    name = "runtime_tar",
    extension = "tar.gz",
    deps = [":runtime_archive"],
)
