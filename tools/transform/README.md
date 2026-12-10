# Transform runtime

`wheelos_transform` owns the query libraries, Cyber transport, static publisher
and vendored tf2. The product owns assembly and deployment. Build with the
managed container and the opt-in development overrides:

```bash
python3 scripts/bzlmod.py dev build --config=cpu //tools/transform:runtime
source bazel-bin/tools/transform/runtime/bin/setup.bash
mainboard -d dag/transform/static_transform.dag
# Alternatively: cyber_launch start launch/transform/static_transform.launch
```

The shared runtime layout collects mainboard, plugin runfiles and DAG/launch
files. It consumes the transform module's explicit runtime contribution.
Components install under `lib/`, with DAG and launch
resources under the common root `dag/transform/` and `launch/transform/`.
`bin/setup.bash` is the same environment entry point for the source-built,
relocated and packaged layouts. Source it from the selected runtime root before
using Python commands or native tools:

```bash
source /absolute/path/to/runtime/bin/setup.bash
mainboard -d dag/transform/static_transform.dag
# Alternatively: cyber_launch start launch/transform/static_transform.launch
```

Relative DAG, launch and configuration keys resolve under the runtime root;
explicit absolute paths may name external files. Bash, Python 3 and compatible
system/SDK libraries are target prerequisites.

Supply the selected vehicle calibration environment described in the module's
README. Missing or invalid calibration must fail startup. A load-only check
does not validate calibration or TF publication:

```bash
python3 tools/hardware/runtime_smoke.py <runtime-directory> \
  --plugin lib/libstatic_transform_component.so
```

Run that check against the source runtime, the installed directory and an extracted
runtime archive. Build the archive with:

```bash
python3 scripts/bzlmod.py dev build --config=cpu //tools/transform:runtime_tar
```

Target-system libraries remain required. Source checkout validation does not
establish Registry or remote release acceptance.

`transform.service` is an optional systemd example, not automatically installed,
enabled or started. Adjust the example `wheelos` service account and `/opt` paths
for the target and provision its readable `/etc/wheelos/transform.env` calibration
environment before deployment. The example routes glog output to stderr/journald,
not the installed runtime tree; any additional file logging needs an explicit
writable target directory. `Type=exec`
reports execution, not calibration readiness or TF availability.
Single-process mainboard shuts down on SIGINT; multi-process Cyber launch
also handles SIGTERM and bounds child shutdown. The service uses SIGINT and an
outer stop timeout. Readiness requires separate application-level evidence.

The reusable migration rationale and contracts are documented in
[modular runtime commands](../../ad_agents/context/framework/build/modular-runtime-command-contract.md).
