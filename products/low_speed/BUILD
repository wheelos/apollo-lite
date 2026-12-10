load("@bazel_skylib//rules:common_settings.bzl", "bool_flag")
load("@core//runtime:runtime.bzl", "runtime_archive", "runtime_product")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("//tools/hardware:runtime.bzl", "selected_hardware_modules")

package(default_visibility = ["//visibility:public"])

bool_flag(
    name = "roadlog",
    build_setting_default = False,
)

config_setting(
    name = "with_roadlog",
    flag_values = {":roadlog": "true"},
)

COMMON_PRODUCT_FILES = {
    "//products/low_speed/conf:global_flagfile": "conf/global_flagfile.txt",
    "//products/low_speed/conf:vehicle_config_data": "conf/vehicles/default/vehicle_param.pb.txt",
    "@wheelos_common//modules/common/vehicle_model:vehicle_model_config_data": "conf/vehicles/default/vehicle_model_config.pb.txt",
}

HARDWARE_MODULES = selected_hardware_modules()

SHARED_MODULES = [
    "@wheelos_common//modules/common/util:proj",
]

ALGORITHM_MODULES_RTK = [
    "@wheelos_control//modules/control",
    "@wheelos_localization//modules/rtk_localization",
    "@wheelos_planning//modules/open_space_planning",
    "@wheelos_transform//modules/transform",
]

ALGORITHM_MODULES_NDT = [
    "@wheelos_control//modules/control",
    "@wheelos_localization//modules/ndt_localization",
    "@wheelos_planning//modules/planning",
    "@wheelos_transform//modules/transform",
]

OPTIONAL_TOOL_MODULES = select({
    ":with_roadlog": ["@wheelos_tool_kit//modules/tools/roadlog"],
    "//conditions:default": [],
})

runtime_product(
    name = "devkit_x86",
    files = COMMON_PRODUCT_FILES | {
        "//products/low_speed/launch:devkit_x86.launch": "launch/low_speed/devkit_x86.launch",
    },
    modules = SHARED_MODULES + HARDWARE_MODULES + ALGORITHM_MODULES_RTK + OPTIONAL_TOOL_MODULES,
)

runtime_archive(
    name = "devkit_x86_archive",
    runtime = ":devkit_x86",
)

pkg_tar(
    name = "devkit_x86_tar",
    extension = "tar.gz",
    package_file_name = "devkit_x86.tar.gz",
    deps = [":devkit_x86_archive"],
)

runtime_product(
    name = "devkit_x86_ndt",
    files = COMMON_PRODUCT_FILES | {
        "//products/low_speed/launch:devkit_x86_ndt.launch": "launch/low_speed/devkit_x86_ndt.launch",
    },
    modules = SHARED_MODULES + HARDWARE_MODULES + ALGORITHM_MODULES_NDT + OPTIONAL_TOOL_MODULES,
)

runtime_archive(
    name = "devkit_x86_ndt_archive",
    runtime = ":devkit_x86_ndt",
)

pkg_tar(
    name = "devkit_x86_ndt_tar",
    extension = "tar.gz",
    package_file_name = "devkit_x86_ndt.tar.gz",
    deps = [":devkit_x86_ndt_archive"],
)

alias(
    name = "runtime",
    actual = ":devkit_x86",
)
