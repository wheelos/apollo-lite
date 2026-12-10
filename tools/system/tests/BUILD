load("@core//runtime:runtime.bzl", "runtime_archive", "runtime_module", "runtime_product")
load("@rules_cc//cc:defs.bzl", "cc_binary")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_python//python:defs.bzl", "py_test")
load(":module_test.bzl", "module_tests")

package(default_visibility = ["//visibility:private"])

exports_files(["models/model_fixture.ts"])

module_tests()

config_setting(
    name = "fake_can",
    flag_values = {
        "@hardware.build//tools/hardware:canbus": "fake",
        "@hardware.build//tools/hardware:vehicle": "devkit",
    },
)

cc_binary(
    name = "record_probe",
    testonly = True,
    srcs = ["record_probe.cc"],
    deps = [
        "@core//cyber/record:record_reader",
        "@wheelos_msgs//wheelos_msgs/chassis_msgs:chassis_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:sensor_image_cc_proto",
    ],
)

cc_binary(
    name = "libsynthetic_sensor.so",
    testonly = True,
    srcs = ["synthetic_sensor.cc"],
    linkshared = True,
    linkstatic = False,
    deps = [
        "@core//cyber",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:sensor_image_cc_proto",
    ],
)

runtime_module(
    name = "vehicle",
    testonly = True,
    components = ["@hardware.vehicle//:component"],
    files = {
        "fixtures/canbus_conf.pb.txt": "conf/vehicle/canbus_conf.pb.txt",
        "fixtures/vehicle.conf": "conf/vehicle/vehicle.conf",
        "fixtures/vehicle.dag": "dag/vehicle/vehicle.dag",
        "fixtures/vehicle.launch": "launch/vehicle/vehicle.launch",
        "fixtures/vehicle_param.pb.txt": "conf/vehicle/vehicle_param.pb.txt",
    },
)

runtime_module(
    name = "sensors",
    testonly = True,
    components = [":libsynthetic_sensor.so"],
    files = {
        "fixtures/synthetic.dag": "dag/sensors/synthetic.dag",
        "fixtures/synthetic.launch": "launch/sensors/synthetic.launch",
    },
)

runtime_product(
    name = "runtime",
    testonly = True,
    cyber_conf = "conf/cyber.pb.conf",
    files = {
        "models/model_fixture.ts": "assets/models/example/model.engine",
    },
    modules = [
        ":vehicle",
        ":sensors",
    ],
    target_compatible_with = select({
        ":fake_can": [],
        "//conditions:default": ["@platforms//:incompatible"],
    }),
)

runtime_archive(
    name = "runtime_archive",
    testonly = True,
    runtime = ":runtime",
)

pkg_tar(
    name = "archive",
    testonly = True,
    extension = "tar.gz",
    deps = [":runtime_archive"],
)

py_test(
    name = "integration",
    size = "medium",
    timeout = "moderate",
    srcs = ["integration_test.py"],
    args = [
        "$(rlocationpath :runtime)",
        "$(rlocationpath :record_probe)",
        "$(rlocationpath :archive)",
    ],
    data = [
        ":archive",
        ":record_probe",
        ":runtime",
    ],
    main = "integration_test.py",
    tags = [
        "exclusive",
        "manual",
    ],
    target_compatible_with = select({
        ":fake_can": [],
        "//conditions:default": ["@platforms//:incompatible"],
    }),
    deps = ["@rules_python//python/runfiles"],
)
