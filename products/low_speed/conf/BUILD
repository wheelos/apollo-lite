load("@rules_pkg//pkg:mappings.bzl", "pkg_attributes", "pkg_filegroup", "pkg_files", "strip_prefix")

package(default_visibility = ["//visibility:public"])

alias(
    name = "vehicle_config_data",
    actual = "//configs/platforms/default:vehicle_param",
)

filegroup(
    name = "global_flagfile",
    srcs = ["global_flagfile.txt"],
)

pkg_files(
    name = "global_flagfile_files",
    srcs = [":global_flagfile"],
    attributes = pkg_attributes(mode = "0644"),
    prefix = "conf",
    strip_prefix = strip_prefix.from_pkg(),
)

pkg_files(
    name = "vehicle_config_files",
    srcs = ["//configs/platforms/default:vehicle_param"],
    attributes = pkg_attributes(mode = "0644"),
    prefix = "conf/vehicles/default",
)

pkg_filegroup(
    name = "package_files",
    srcs = [
        ":global_flagfile_files",
        ":vehicle_config_files",
    ],
)
