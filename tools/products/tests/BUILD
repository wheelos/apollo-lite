load("@core//runtime:runtime.bzl", "runtime_archive", "runtime_module", "runtime_product")
load("@rules_cc//cc:defs.bzl", "cc_binary")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_python//python:defs.bzl", "py_test")

package(default_visibility = ["//visibility:private"])

cc_binary(
    name = "libalpha.so",
    testonly = True,
    srcs = [
        "alpha.cc",
        "fixtures/runtime_fixture.h",
    ],
    linkshared = True,
    linkstatic = False,
    deps = [
        "@core//cyber",
        "@core//cyber/common:resource_manager",
        "@wheelos_msgs//wheelos_msgs/chassis_msgs:chassis_cc_proto",
    ],
)

cc_binary(
    name = "libbeta.so",
    testonly = True,
    srcs = [
        "beta.cc",
        "fixtures/runtime_fixture.h",
    ],
    linkshared = True,
    linkstatic = False,
    deps = [
        "@core//cyber",
        "@core//cyber/common:resource_manager",
        "@wheelos_msgs//wheelos_msgs/chassis_msgs:chassis_cc_proto",
    ],
)

runtime_module(
    name = "alpha",
    testonly = True,
    components = [":libalpha.so"],
    files = {
        "alpha.conf": "conf/alpha/component.conf",
        "alpha.dag": "dag/alpha/component.dag",
        "model.bin": "assets/models/alpha/fixture/model.bin",
    },
)

runtime_module(
    name = "beta",
    testonly = True,
    components = [":libbeta.so"],
    files = {
        "beta.conf": "conf/beta/component.conf",
        "beta.dag": "dag/beta/component.dag",
    },
)

runtime_product(
    name = "single",
    testonly = True,
    modules = [":alpha"],
)

runtime_product(
    name = "combined",
    testonly = True,
    files = {
        "beta_product.conf": "conf/beta/component.conf",
        "combined.launch": "launch/autonomy/combined.launch",
    },
    modules = [
        ":alpha",
        ":beta",
    ],
)

runtime_archive(
    name = "combined_archive",
    testonly = True,
    runtime = ":combined",
)

pkg_tar(
    name = "combined_tar",
    testonly = True,
    extension = "tar.gz",
    deps = [":combined_archive"],
)

py_test(
    name = "integration",
    size = "medium",
    timeout = "long",
    srcs = ["integration_test.py"],
    args = [
        "$(rlocationpath :single)",
        "$(rlocationpath :combined)",
        "$(rlocationpath :combined_tar)",
    ],
    data = [
        ":combined",
        ":combined_tar",
        ":single",
    ],
    main = "integration_test.py",
    tags = ["exclusive"],
    deps = ["@rules_python//python/runfiles"],
)
