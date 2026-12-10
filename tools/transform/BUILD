load("@core//runtime:runtime.bzl", "runtime_archive", "runtime_product")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")

package(default_visibility = ["//visibility:public"])

runtime_product(
    name = "runtime",
    modules = ["@wheelos_transform//modules/transform"],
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

filegroup(
    name = "exported_source_files",
    srcs = glob(
        ["**/*"],
        allow_empty = True,
    ),
    visibility = ["//visibility:public"],
)
