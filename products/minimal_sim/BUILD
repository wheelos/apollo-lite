load("@core//runtime:runtime.bzl", "runtime_archive", "runtime_product")
load("@rules_pkg//pkg:tar.bzl", "pkg_tar")
load("@rules_python//python:defs.bzl", "py_test")

package(default_visibility = ["//visibility:public"])

PRODUCT_FILES = {
    "conf/global_flagfile.txt": "conf/global_flagfile.txt",
    "conf/monitor.conf": "conf/monitor/monitor.conf",
    "conf/simulation.conf": "conf/simulation/simulation.conf",
    "dag/monitor.dag": "dag/monitor/monitor.dag",
    "launch/minimal_sim.launch": "launch/minimal_sim/minimal_sim.launch",
    "//products/low_speed/conf:vehicle_config_data": "conf/vehicles/default/vehicle_param.pb.txt",
    "@wheelos_common//modules/common/vehicle_model:vehicle_model_config_data": "conf/vehicles/default/vehicle_model_config.pb.txt",
}

MINIMAL_SIM_MODULES = [
    "@wheelos_common//modules/common/util:proj",
    "@wheelos_control//modules/control",
    "@wheelos_localization//modules/rtk_localization",
    "@wheelos_map//modules/map:runtime_module",
    "@wheelos_safety//modules/collision_guardian",
    "@wheelos_safety//modules/guardian",
    "@wheelos_safety//modules/monitor",
    "@wheelos_simulation//modules/simulation:runtime_module",
    "@wheelos_transform//modules/transform",
]

runtime_product(
    name = "minimal_sim",
    files = PRODUCT_FILES,
    modules = MINIMAL_SIM_MODULES,
)

runtime_archive(
    name = "minimal_sim_archive",
    runtime = ":minimal_sim",
)

pkg_tar(
    name = "minimal_sim_tar",
    extension = "tar.gz",
    package_file_name = "minimal_sim.tar.gz",
    deps = [":minimal_sim_archive"],
)

py_test(
    name = "minimal_sim_contract_test",
    size = "medium",
    srcs = ["minimal_sim_contract_test.py"],
    data = [":minimal_sim"],
    main = "minimal_sim_contract_test.py",
)
