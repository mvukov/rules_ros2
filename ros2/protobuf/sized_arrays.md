# Plan: Sized arrays as sized containers via `ros2_field_options.proto`

## Context

Both generators always emit dynamic arrays (`T[]`) for `bytes` fields and
`repeated T` fields. Users need a way to annotate proto fields to emit
**fixed-size arrays** (`T[N]`) in ROS 2 msg format. Fixed-size arrays avoid
heap allocation in the ROS 2 message types and serialization layer, which
matters for performance-critical types (hashes, fixed-length point clouds,
pose arrays, etc.).

### Sized-container model

A sized array `T[N]` is treated as a **capacity-bounded container**, not an
exact-count buffer. The number of valid elements may be less than `N`. For
each annotated field `<name>` the `.msg` generator emits:

1. `uint32 <UPPER_NAME>_MAX_SIZE=N`: a named constant declaring the capacity.
2. `T[N] <name>`: the fixed-size storage buffer.
3. `uint32 <name>_actual_size`: the number of valid elements in the buffer.

The converters use `<name>_actual_size` in **both directions**:

- `ToRos`: sets `<name>_actual_size` to the proto element count, clamped to
  `N`. Elements past `N` are silently dropped (see "Open questions").
- `ToProto`: copies the first `<name>_actual_size` elements, clamped to `N` so
  a corrupt ROS message cannot cause an out-of-bounds read.

The converters overwrite every field of their output (see README), so output
messages can be reused across calls. For sized arrays this means `ToRos` also
resets the elements in `[actual_size, N)` to their default value. This also
matters on the wire: ROS serializes all `N` elements of a fixed-size array, so
stale elements from a previous conversion would otherwise be published.

### Option mechanism

A custom proto field option `(ros2.msg.array_size) = N`, defined in
`ros2/protobuf/ros2_field_options.proto`. protoc serializes it as an extension
inside `FieldOptions` in the descriptor set. The generators don't link the
extension, so the Python runtime keeps it as an unknown field and the
generators read it with `google.protobuf.unknown_fields.UnknownFieldSet` (no
`py_proto_library` target needed).

Note: `Message.UnknownFields()` cannot be used: as of protobuf 36 it raises
`NotImplementedError` and points to `unknown_fields.UnknownFieldSet`.

---

## New file: `ros2/protobuf/ros2_field_options.proto`

```protobuf
syntax = "proto3";

package ros2.msg;

import "google/protobuf/descriptor.proto";

extend google.protobuf.FieldOptions {
  // Fixed array size of the generated ROS .msg field.
  // Valid on singular bytes fields and repeated fields of any type.
  // When N > 0 the generator emits T[N] instead of T[].
  // 0 (the default) means a dynamic array.
  uint32 array_size = 50000;
}
```

Field numbers 50000-99999 are reserved for internal use within an
organization. Before the option is published, request a number from the
[global extension registry](https://github.com/protocolbuffers/protobuf/blob/main/docs/options.md)
and use that instead.

---

## Changes

### 1. `ros2/protobuf/BUILD.bazel`

Add a public `proto_library` for the options file, so user `proto_library`
targets can depend on it:

```python
proto_library(
    name = "ros2_field_options_proto",
    srcs = ["ros2_field_options.proto"],
    visibility = ["//visibility:public"],
    deps = ["@com_google_protobuf//:descriptor_proto"],
)
```

The `py_binary` targets need no new deps.

### 2. `ros2/protobuf/defs.bzl`: skip option-only protos in the aspects

The aspects walk `deps`, so they would reach `ros2_field_options_proto` and
`descriptor_proto` and try to convert them. Both fail validation: the first
has no message, the second has many. These targets only carry options and
must not produce ROS packages.

- Add a list of skipped `proto_library` labels:
  `//ros2/protobuf:ros2_field_options_proto` and
  `@com_google_protobuf//:descriptor_proto`.
- In `_proto_to_ros2_msg_aspect_impl`, return a `Ros2InterfaceInfo` with no
  sources for skipped targets, without running the generator.
- In `_collect_dep_proto_args`, ignore skipped deps: no `--dep_mapping` and no
  `--dep_descriptor_set` (no message type can reference them).
- Do the same in `cpp_proto_ros2_converter_aspect`: no converter library and no
  dep include for skipped targets.
- Check that the downstream interface aspects in `ros2/interfaces.bzl`
  (`idl_adapter_aspect`, `type_description_aspect`, `c_generator_aspect`,
  `cpp_generator_aspect`) handle a `Ros2InterfaceInfo` without sources, or
  skip those targets in the same way. This is the riskiest part of the change:
  verify it first, with a `cpp_proto_ros2_converter_library` over a proto that
  imports the options file.

### 3. `ros2/protobuf/proto_to_ros2.py`: shared helper and validation

Add a helper used by both generators:

```python
from google.protobuf import unknown_fields

# Field number of the (ros2.msg.array_size) FieldOptions extension.
ARRAY_SIZE_FIELD_NUMBER = 50000


def array_size(field):
    """Returns the (ros2.msg.array_size) of a field, or 0 if not set."""
    for unknown_field in unknown_fields.UnknownFieldSet(field.options):
        if unknown_field.field_number == ARRAY_SIZE_FIELD_NUMBER:
            return unknown_field.data  # Varint: an int.
    return 0
```

Extend `validate_file()`, so both generators reject the same protos. For each
active (non-deprecated) field with `array_size(field) > 0`:

- The field must be a singular `bytes` field or a repeated field, otherwise:
  `field "x" has array_size=3 but is not a bytes field or a repeated field.`
- `<name>_actual_size` must not be the name of another field.
- `<UPPER_NAME>_MAX_SIZE` must not be the name of an enum constant emitted for
  the message.

Deprecated fields are skipped as before, so an `array_size` on a deprecated
field is ignored.

### 4. `.msg` generation

`proto_to_ros2_msg.py`:

- `_ros_field_type()` returns `T[N]` instead of `T[]` when
  `array_size(field) > 0`. For `bytes` that is `uint8[N]`.
- Pass `array_size=proto_to_ros2.array_size` to the template.

`message.msg.em`, in the field loop:

```
@[for field in fields]@
@[  if array_size(field)]@
uint32 @(field.name.upper())_MAX_SIZE=@(array_size(field))
@(ros_field_type(field)) @(field.name)
uint32 @(field.name)_actual_size
@[  else]@
@(ros_field_type(field)) @(field.name)
@[  end if]@
@[end for]@
```

Enum constants are emitted before the field loop and the `MAX_SIZE` constants
inline in it. ROS allows constants anywhere in a `.msg`, so there is no
ordering problem.

| Field kind                | Before      | After (`array_size` N > 0) |
| ------------------------- | ----------- | -------------------------- |
| `repeated` message        | `pkg/Msg[]` | `pkg/Msg[N]`               |
| `repeated` enum           | `int32[]`   | `int32[N]`                 |
| `repeated` scalar, string | `T[]`       | `T[N]`                     |
| `bytes` (singular)        | `uint8[]`   | `uint8[N]`                 |

### 5. Converter generation

`proto_to_ros2_converter.py`:

- Add `array_size: int = 0` to `_Field`, set from
  `proto_to_ros2.array_size(field)` in `_fields()`.

`proto_converters.cc.em`:

- If any field is sized, include `<algorithm>`, `<array>`, `<cstddef>` and
  `<cstdint>`, and add a helper to the anonymous namespace:

  ```cpp
  // Resets the elements past the valid ones, as the converters overwrite
  // their outputs and ROS serializes all elements of a fixed-size array.
  template <typename T, std::size_t N>
  void ResetTail(std::array<T, N>* array, std::size_t size) {
    std::fill(array->begin() + size, array->end(), T{});
  }
  ```

- Add a branch for sized fields (`f.array_size`) before the existing branches
  in `ToRos` and `ToProto`. Each one declares a local `<name>_size`, which is
  unique per field, so no `{ }` blocks are needed. Enum elements go through
  the generated switch functions (`f.enum.to_ros_fn` / `f.enum.to_proto_fn`),
  as with dynamic arrays. Generated code for `N` = 32/3/4:

**`bytes` (singular):**

```cpp
// ToRos
const uint32_t hash_size =
    static_cast<uint32_t>(std::min<std::size_t>(proto.hash().size(), 32));
ros->hash_actual_size = hash_size;
std::copy_n(reinterpret_cast<const uint8_t*>(proto.hash().data()), hash_size,
            ros->hash.begin());
ResetTail(&ros->hash, hash_size);

// ToProto
const uint32_t hash_size = std::min<uint32_t>(ros.hash_actual_size, 32);
proto->mutable_hash()->assign(reinterpret_cast<const char*>(ros.hash.data()),
                              hash_size);
```

**Repeated scalar or string** (ROS type `std::array<T, N>`):

```cpp
// ToRos
const uint32_t coords_size =
    static_cast<uint32_t>(std::min(proto.coords_size(), 3));
ros->coords_actual_size = coords_size;
std::copy_n(proto.coords().begin(), coords_size, ros->coords.begin());
ResetTail(&ros->coords, coords_size);

// ToProto
const uint32_t coords_size = std::min<uint32_t>(ros.coords_actual_size, 3);
proto->mutable_coords()->Assign(ros.coords.begin(),
                                ros.coords.begin() + coords_size);
```

**Repeated message** (ROS type `std::array<MsgT, N>`):

```cpp
// ToRos
const uint32_t pts_size = static_cast<uint32_t>(std::min(proto.pts_size(), 4));
ros->pts_actual_size = pts_size;
for (uint32_t i = 0; i < pts_size; ++i) {
  <ns>::proto_converters::ToRos(proto.pts(i), &ros->pts[i]);
}
ResetTail(&ros->pts, pts_size);

// ToProto
const uint32_t pts_size = std::min<uint32_t>(ros.pts_actual_size, 4);
// Cleared elements are kept and reused by add_pts().
proto->clear_pts();
proto->mutable_pts()->Reserve(static_cast<int>(pts_size));
for (uint32_t i = 0; i < pts_size; ++i) {
  <ns>::proto_converters::ToProto(ros.pts[i], proto->add_pts());
}
```

**Repeated enum** (ROS type `std::array<int32_t, N>`):

```cpp
// ToRos
const uint32_t kinds_size =
    static_cast<uint32_t>(std::min(proto.kinds_size(), 4));
ros->kinds_actual_size = kinds_size;
for (uint32_t i = 0; i < kinds_size; ++i) {
  ros->kinds[i] = SizedEnumKindToRos(proto.kinds(i));
}
ResetTail(&ros->kinds, kinds_size);

// ToProto
const uint32_t kinds_size = std::min<uint32_t>(ros.kinds_actual_size, 4);
proto->clear_kinds();
proto->mutable_kinds()->Reserve(static_cast<int>(kinds_size));
for (uint32_t i = 0; i < kinds_size; ++i) {
  proto->add_kinds(SizedEnumKindToProto(ros.kinds[i]));
}
```

### 6. Test protos: `ros2/test/protobuf/`

**`sized_bytes.proto`**, a singular `bytes` field with and without a size:

```protobuf
syntax = "proto3";

package ros2.test.protobuf;

import "ros2/protobuf/ros2_field_options.proto";

message SizedBytes {
  bytes hash = 1 [(ros2.msg.array_size) = 32];
  bytes raw = 2;
}
```

**`sized_array.proto`**, repeated scalar, string and message fields:

```protobuf
syntax = "proto3";

package ros2.test.protobuf;

import "ros2/protobuf/ros2_field_options.proto";
import "ros2/test/protobuf/point.proto";

message SizedArray {
  repeated float coords = 1 [(ros2.msg.array_size) = 3];
  repeated float dynamic = 2;
  repeated string names = 3 [(ros2.msg.array_size) = 2];
  repeated Point pts = 4 [(ros2.msg.array_size) = 4];
}
```

**`sized_enum.proto`**, a repeated enum with a deprecated value:

```protobuf
syntax = "proto3";

package ros2.test.protobuf;

import "ros2/protobuf/ros2_field_options.proto";

message SizedEnum {
  enum Kind {
    KIND_NONE = 0;
    KIND_A = 1;
    KIND_B = 2 [deprecated = true];
  }
  repeated Kind kinds = 1 [(ros2.msg.array_size) = 4];
}
```

Error cases, one file each:

- **`sized_scalar.proto`:** `int32 x = 1 [(ros2.msg.array_size) = 3];`
- **`sized_name_clash.proto`:** a sized `values` plus an `int32 values_actual_size` field.
- **`sized_deprecated.proto`:** `int32 x = 1 [deprecated = true, (ros2.msg.array_size) = 3];`. This is accepted, and the field is skipped.

### 7. `ros2/test/protobuf/BUILD.bazel`

- Add a `proto_library` per test proto, each depending on
  `//ros2/protobuf:ros2_field_options_proto` (and `:point_proto` for
  `sized_array_proto`), and add them to the `data` of
  `proto_to_ros2_msg_tests`.
- Add `cpp_proto_ros2_converter_library` targets for `sized_bytes_proto`,
  `sized_array_proto` and `sized_enum_proto`, and add them to the deps of
  `converter_tests`. This also covers the aspect changes from step 2.

### 8. Python tests: `ros2/test/protobuf/tests.py`

Follow the existing style: full reference outputs in module-level constants,
and `test_given_…_when_…_expect_…` names.

- `TestConvertFields`, with full `.msg` outputs:

  - `test_given_sized_bytes_when_converted_expect_sized_container`
  - `test_given_sized_repeated_fields_when_converted_expect_sized_containers`
  - `test_given_sized_enum_when_converted_expect_sized_container`
  - `test_given_sized_deprecated_field_when_converted_expect_field_skipped`

  For example, `_SIZED_ARRAY_MSG`:

  ```
  # Generated from proto source: ros2/test/protobuf/sized_array.proto

  uint32 COORDS_MAX_SIZE=3
  float32[3] coords
  uint32 coords_actual_size
  float32[] dynamic
  uint32 NAMES_MAX_SIZE=2
  string[2] names
  uint32 names_actual_size
  uint32 PTS_MAX_SIZE=4
  ros2_test_protobuf_point_proto_ros_msgs/Point[4] pts
  uint32 pts_actual_size
  ```

- `TestRejectInvalidProto`:
  - `test_given_sized_singular_scalar_when_converted_expect_error`
  - `test_given_sized_field_name_clash_when_converted_expect_error`
- `TestConverterRendering`, with full `.h`/`.cc` outputs:
  - `test_given_sized_bytes_when_rendered_expect_clamped_copies`
  - `test_given_sized_repeated_fields_when_rendered_expect_clamped_copies`
  - `test_given_sized_enum_when_rendered_expect_clamped_conversions`
- `TestConverterValidation`:
  - `test_given_sized_singular_scalar_when_rendered_expect_error`

### 9. C++ runtime tests: `ros2/test/protobuf/converter_tests.cc`

For each of `SizedBytes`, `SizedArray` and `SizedEnum`:

- `GivenFewerElementsThanCapacity_WhenToRos_ExpectActualSizeAndDefaultTail`
- `GivenMoreElementsThanCapacity_WhenToRos_ExpectClampedToCapacity`
- `GivenActualSizeAboveCapacity_WhenToProto_ExpectClampedToCapacity`
- `GivenProto_WhenRoundTrip_ExpectSameProto`, with at most N elements.
- `GivenReusedOutputs_WhenConvertedAgain_ExpectSameAsFreshOutputs`: convert a
  full container, then a shorter one, into the same output.

For `SizedEnum`, a deprecated value converts to `KIND_NONE`.

### 10. `ros2/protobuf/README.md`

Add a **Sized arrays** section:

- The `(ros2.msg.array_size)` option, how to import it
  (`import "ros2/protobuf/ros2_field_options.proto";` and a dep on
  `//ros2/protobuf:ros2_field_options_proto`), and where it is valid.
- The sized-container model: capacity vs. actual count, the emitted triple
  (`MAX_SIZE` constant, `T[N]` field, `_actual_size` field), with an example.
- What the converters do: clamping in both directions, and resetting the
  elements past `_actual_size`.
- Add rows to the type mapping table (`repeated T` with `array_size` → `T[N]`,
  `bytes` with `array_size` → `uint8[N]`) and the new validation rules to
  "Limitations and constraints".

---

## Open questions

- **Overflow in `ToRos`:** a proto with more than `N` elements is silently
  truncated. The alternative is to report it, e.g. a `bool` return value or
  a check in debug builds. That changes the converter API, so it is deferred.
- **Bounded arrays:** ROS also has bounded dynamic arrays (`T[<=N]`), which
  map to a bounded vector in C++ and need no `_actual_size` field. They could
  be a second option (e.g. `(ros2.msg.max_size)`). Out of scope here.
- **Extension field number:** `array_size` uses 50000, from the range reserved
  for internal use within an organization. A number from the global extension
  registry is needed before the option is published. When the number changes,
  `ARRAY_SIZE_FIELD_NUMBER` in `proto_to_ros2.py` must change with it.
- **Other option-only protos:** the aspects skip a fixed list of labels
  (`//ros2/protobuf:ros2_field_options_proto` and
  `@com_google_protobuf//src/google/protobuf:descriptor_proto`, the target
  behind the `@com_google_protobuf//:descriptor_proto` alias). A user
  `proto_library` that only defines its own options, or depends on another
  proto without messages, still fails validation. A general rule (e.g. skip
  protos without a top-level message, or an attribute listing skipped labels)
  is deferred.

---

## Verification

```
bazel test //ros2/test/protobuf:all
bazel test //...  # Root and examples.
```

All new tests must pass. All existing tests must keep passing.
