# Houston: critical assessment

Snapshot of `ros2/houston` as of commit `bdc5588` on `feature/houston`
(2026-12-20). Focus: what users can get wrong in launch descriptions and target
or dependency definitions, and the surprises that show up when running an app.

"Verified" means it was reproduced or traced through the code. Everything
else comes from reading the code.

## Critical: wrong behavior with no error

### 1. buildifier silently reorders `deps` (verified, documented)

buildifier, which the repo's pre-commit runs, sorts `deps` alphabetically:

```starlark
deps = [":zeta_base", ":alpha_override"]  # written
deps = [":alpha_override", ":zeta_base"]  # after buildifier
```

**Decision:** keep `deps` as-is. Users must not rely on the order of `deps`.
The guaranteed precedence is: an upper-level target overrides all of its deps.
If sibling deps set the same parameter or environment variable, resolve it in
the upper-level target. This is documented in the `ros2_launch` rule and
`deps` attribute docs in `houston.bzl`.

Remaining risk: a sibling conflict that isn't resolved upstream still
resolves silently in sorted label order. A build-time warning or error for
conflicting keys between siblings would close this gap.

### 2. The host environment is wiped except for PATH (verified, resolved)

`only-env` makes ground_control call `env_clear()`
(`third_party/ground_control/command.rs`). Processes get only `PATH`,
`ROS_HOME`, `ROS_LOG_DIR` and the variables from the launch description. For
example, `ROS_DOMAIN_ID` set in the shell is not passed on unless the launch
description asks for it.

**Decision:** this is intentional: processes get only what they need.
Variables from the launching environment are an explicit opt-in:

```python
entity.EnvironmentVariable(name='ROS_DOMAIN_ID', passthrough=True)
```

- Set exactly one of `value` or `passthrough=True`. `EnvironmentVariable`
  enforces this when it is created.
- A passthrough variable goes into `only-env` but not into `env`.
  ground_control fails at startup if it isn't set.
- The last definition of a name wins, fixed or passthrough, so an upper level
  can pin a variable that a dep passes through, or the reverse.
- `ROS_HOME`, `ROS_LOG_DIR` and `PATH` are always passed, so declaring them as
  passthrough is an error.

### 3. List parameters append instead of replace (resolved)

The deepmerge strategy for lists was `append_unique`. If the base set
`topics: [a, b]` and the override set `topics: [c]`, the result was
`[a, b, c]`, while ROS parameter-file semantics replace the whole value.

**Decision:** lists are overridden. Only dicts merge recursively; lists,
scalars and type conflicts are replaced by the later definition.

### 4. Parameter keys merge only when spelled identically (resolved)

Overrides merged by string key, so `/talker` and `talker` stayed separate
keys and rcl picked the winner. Keys for nodes that weren't launched were
silently ignored by ROS.

**Decision:** parameter files are cross-checked against the launched nodes at
build time:

- Node keys are canonicalized before merging. `talker`, `/talker` and the
  nested form `ns: {talker: ...}` all become `/ns/talker`, so overrides merge
  regardless of spelling. The merged file uses the flat form.
- A key for a node that isn't a launched `RosNode` is a build error. The
  error names the file and the key, and the user cleans the file up. Only
  `RosNode` names count: a `Process` never gets `--params-file`.
- Wildcards follow rcl: `*` matches one name segment, `**` any number of
  segments. `/**` is always allowed. Any other wildcard must match at least
  one node.
- A node entry without `ros__parameters`, or with other keys next to it, is a
  build error.
- For this to work, the check must know each node's real name. `RosNode` has
  a `namespace` field, and renaming through `__ns` or `__node` in
  `remappings` or `ros_arguments` is a build error.

Expected usage: nominal parameter files per node or per small launch, plus
separate files for integration tests. A robot-wide file can't be reused in a
launch that runs only some of its nodes.

### 5. Runtime arguments are silently dropped (verified, resolved)

`launch.sh.tpl` was `exec ground_control config`, with no `"$@"`, so
`bazel run //x -- use_sim_time:=true` had no error and no effect.

**Decision:** there are no ROS-style launch arguments. Variants are build-time
targets: a dep plus parameter files, composition, or the same `launch_desc`
with different `launch_desc_args`. Parameters are passed primarily via files.
`RosNode` deliberately has no inline parameters, which are a source of
confusion and bugs.

The launcher forwards arguments to ground_control, which accepts:

- `--check`: validates the config without starting processes.
- `--override-params-file <absolute path>`, repeatable: for values that are
  only known at deploy time, e.g. an external config directory with no
  default in any parameter file. Houston marks ROS nodes with
  `ros-node = true` in the generated config (`ros_config.rs`).
  ground_control appends `--ros-args --params-file <path>` to every ROS
  node's command, so the override takes precedence over the merged file.
  The path must be absolute and exist.

Anything else fails with clap's "unexpected argument" error.

Remaining risk: override files bypass the build-time parameter cross-check
(#4). Typos and keys for nodes that aren't launched are silently ignored by
rcl. This is a deliberate escape hatch.

## High: works under `bazel run`, breaks elsewhere

### 6. Everything depends on the working directory being the runfiles root

Executables, the merged params file, the ground_control binary and
`$(rootpath)` values are all relative `short_path`s. `bazel run` happens to
work. These fail: running `bazel-bin/...` directly, a `rules_pkg` tarball,
and a container entrypoint. You get "not found", or a node starts with no
params.

Fix: have the launcher `cd` into its runfiles directory, or resolve paths
against `$RUNFILES_DIR`.

### 7. Hard-coded paths in launch descriptions are fragile

`executable='chatter/talker'` and `ParametersFile(path='chatter/params.yaml')`
encode Bazel's file layout in Python.

- Executables are validated. Paths in `arguments` and env values, e.g.
  `CYCLONEDDS_URI=file://...`, are not, so a wrong path fails only at runtime.
- `$(execpath)` or `$(location)` in `launch_desc_args` pass the build but point
  into `bazel-out` at runtime. Only `$(rootpath)` is correct.
- If the module is consumed as a dependency, `short_path` gains a
  `../<canonical_repo>/` prefix, and a hard-coded `chatter/talker` breaks.

### 8. `parameters` and `data` are easy to mix up, and mistakes show up late

- Files in `parameters` are **not** in runfiles; only the merged yaml is. A
  node that reads its own yaml at runtime won't find it.
- Files in `parameters` that no `ParametersFile` references are silently
  ignored.
- `launch_desc_args` can expand only `nodes` and `data`, not `parameters`.
  There is no way to point at an external or generated yaml: the generator
  needs an exec path, while `rootpath` gives a runfiles path.
- With sandboxing off (`--spawn_strategy=local`), a `ParametersFile` that
  isn't listed in `parameters` still builds from the source tree. It isn't
  tracked, so the config can go stale.

Suggestion: drop string paths for parameters. Generate parameter entries from
the `parameters` attribute in label order, or reference them by key through
args.

## Medium: semantics that will surprise

### 9. Start order does not mean readiness

ground_control starts processes in sequence but doesn't wait for any of them
to be ready. Roudi listed first doesn't guarantee it's up before the talker
connects. ground_control has `pre`/`post` hooks, but Houston doesn't expose
them.

### 10. Any process that exits stops the whole launch (phase 1 resolved)

In ground_control, a daemon that exits, even cleanly, triggers shutdown of
everything. So one-shot helpers such as calibration loaders or
`ros2 param set` scripts couldn't be used.

**Decision:** `Process` (and `RosNode`) has a `lifecycle`, implemented in
phases:

1. **Done:** `Lifecycle.DAEMON` (default) and `Lifecycle.ONESHOT`.
   - A one-shot becomes a ground_control `pre` command. It runs to
     completion before the processes after it are started, and its exit
     doesn't stop the launch.
   - A non-zero exit aborts startup: everything already started is stopped
     in reverse order.
   - Override parameters files apply to one-shot ROS nodes too.
   - A launch with only one-shots runs them and then exits cleanly:
     `groundcontrol::run` doesn't wait for a signal when no daemon is running.
   - Startup order is guaranteed only within a launch description and between
     an upper level and its deps, not between sibling deps (#1).
   - TODO: add an integration test. A one-shot should delay the processes
     after it until it exits, and a failing one-shot should abort startup.
     So far this was checked manually with throwaway targets.
2. **Next:** `timeout_s` for one-shots. Today a hanging one-shot blocks
   startup forever, and Ctrl-C doesn't help, because ground_control only reads
   its shutdown signal after startup.
   - Verified with ground_control and a `pre = sleep 30`. Two SIGINTs during
     the `pre` were ignored. The command runs in its own process group
     (`group_spawn`), so the terminal's Ctrl-C doesn't reach it either. When
     it finished, ground_control still started the next process, then acted
     on the queued SIGINT and shut everything down right away.
   - Only SIGKILL or SIGQUIT stops ground_control during a hanging `pre`.
     The hanging command would likely be left running as an orphan (not
     tested).
   - This affects any startup that blocks, not only one-shots.
   - Fix: in `groundcontrol::run`, `tokio::select!` each `start_process`
     against the shutdown signal. If the signal wins, kill the running
     command's process group, stop the processes already started in reverse
     order (as an aborted startup does), and exit without starting anything
     else. `run_process_command` must keep the command's control handle (it
     currently drops `_control`) so the command can be killed. `timeout_s` is
     then another branch of the same `select!`.
3. **Later:** `Lifecycle.BACKGROUND`. It runs alongside the daemons: exit 0
   is fine, while a non-zero exit stops the launch. This needs a `may-exit`
   flag in ground_control's `ProcessConfig`.

### 11. Composition is additive only

An upper level can override env and params. It cannot:

- remove a dep's process;
- change a dep's process arguments or remappings;
- re-parameterize a dep's `launch_desc_args`, which are frozen per target.

Redefining a node name fails with "not unique". Users will want "the same
base, but without node X" or "with roudi config Y", and will have to copy the
base.

### 12. Fragments can't exist on their own (resolved)

The zero-process rule meant an env-only or params-only reusable target failed
to build, so `bazel build //...` broke as soon as someone added one.

**Decision:** a launch without processes is legitimate. The build-time check
is gone. When the config has no processes, ground_control's `main` prints
"There are no processes to launch; exiting." right after reading it, and
exits 0.

### 13. Any executable from the whole dependency tree can be launched

Validation checks an executable against the union of all `nodes` in the dep
tree.

- A description can launch a node declared only in a dep's `nodes`, which
  hides coupling.
- A node listed in `nodes` but never launched is silently bundled into
  runfiles.

### 14. `Process` versus `RosNode` is not checked

- Using `Process` for a ROS node gives no params, no `__node` rename and no
  remaps, and nothing warns about it.
- Using `RosNode` for a non-ROS binary such as roudi passes `--ros-args`,
  which fails at runtime.
- ~~There is no namespace field.~~ Resolved with #4: `RosNode.namespace`.

### 15. `{{VAR}}` in arguments is a hidden template language

ground_control substitutes `{{ NAME }}` in arguments from the environment at
runtime and fails on unknown names. Houston doesn't document this. It is
mostly harmless, but it interacts with #2: substitution can only see the
allowed variables.

## Low

### 16. Build-time Python is a trap for some users

- Launch descriptions run in the exec configuration. With remote execution,
  anything that reads `os.environ`, the hostname or the platform bakes in the
  build machine's values, and Bazel doesn't track them for invalidation.
- Nothing enforces "import only `entity`". `yaml`, `toml` and `deepmerge` are
  importable because the generator depends on them, so users can couple to
  them without noticing.

### 17. Parameters round-trip through PyYAML

The merged file is re-serialized by PyYAML, which follows YAML 1.1. Scalars
can change form: `yes` and `on` become booleans, and quoting changes. Mostly
harmless, but the shipped file isn't the file the user wrote.

### 18. Diamonds are deduplicated but still order-sensitive

With A → [B, C], where B and C both depend on D, the order is D, B, C, A.
Whichever of B and C comes later in A's `deps` wins conflicts between them.
Per #1, that order is not part of the contract (it's effectively alphabetical):
A must resolve such conflicts itself.

## Suggested priorities

1. #6 (working directory): a small launcher change, and it unblocks packaging.
