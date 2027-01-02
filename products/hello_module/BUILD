load("@core//runtime:runtime.bzl", "runtime_archive", "runtime_module", "runtime_product")
load("@rules_cc//cc:defs.bzl", "cc_binary")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_python//python:defs.bzl", "py_test")

package(default_visibility = ["//visibility:public"])

cc_binary(
    name = "libhello_module_component.so",
    srcs = ["hello_component.cc"],
    linkshared = True,
    deps = [
        "@core//cyber",
        "@wheelos_msgs//wheelos_msgs/chassis_msgs:chassis_cc_proto",
    ],
)

runtime_module(
    name = "hello_module_lib",
    components = [":libhello_module_component.so"],
)

runtime_product(
    name = "hello_module",
    files = {
        "dag/hello_module.dag": "dag/hello_module/hello_module.dag",
        "launch/hello_module.launch": "launch/hello_module/hello_module.launch",
    },
    modules = [":hello_module_lib"],
)

runtime_archive(
    name = "hello_module_archive",
    runtime = ":hello_module",
)

pkg_tar(
    name = "hello_module_tar",
    extension = "tar.gz",
    package_file_name = "hello_module.tar.gz",
    deps = [":hello_module_archive"],
)

py_test(
    name = "hello_module_contract_test",
    size = "small",
    srcs = ["hello_module_contract_test.py"],
    data = [":hello_module"],
    main = "hello_module_contract_test.py",
)
