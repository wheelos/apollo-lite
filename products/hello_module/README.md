# Hello Module Template

Minimal runnable template showing how to build a custom WheelOS Cyber RT
component (`TimerComponent`), package it as a `runtime_product`, and verify its
layout with a contract test.

```bash
python3 scripts/bzlmod.py dev test --config=cpu --config=opt \
  //products/hello_module:hello_module_contract_test
python3 scripts/bzlmod.py dev build --config=cpu --config=opt \
  //products/hello_module:hello_module //products/hello_module:hello_module_tar

source bazel-bin/products/hello_module/hello_module/bin/setup.bash
python3 scripts/preflight.py
cyber_launch start launch/hello_module/hello_module.launch
```

Inspect the heartbeat in another sourced terminal:

```bash
cyber_channel hz /hello_module/heartbeat
```

Copy this directory into your own peer product repository to start a new module or
product.
