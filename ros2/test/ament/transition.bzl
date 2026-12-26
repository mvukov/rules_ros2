"""Test helper for reaching targets via a transitioned edge."""

def _transition_impl(_settings, _attr):
    return {"//ros2/test/ament:transitioned": True}

_transition = transition(
    implementation = _transition_impl,
    inputs = [],
    outputs = ["//ros2/test/ament:transitioned"],
)

def _transitioned_deps_impl(_ctx):
    return []

transitioned_deps = rule(
    doc = "Depends on `deps` in a configuration that differs from the one of this target.",
    implementation = _transitioned_deps_impl,
    attrs = {"deps": attr.label_list(cfg = _transition)},
)
