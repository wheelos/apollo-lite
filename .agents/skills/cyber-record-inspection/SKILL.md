---
name: "cyber-record-inspection"
description: "Inspect Apollo Cyber Record metadata and embedded protobuf schemas safely with bounded Python cyber_record samples."
---

# Cyber Record Inspection

## When to use

Use this skill to inventory Apollo Cyber Record files, inspect their channel
and message-type schema, sample-decode protobuf messages, or prepare a
read-only sensor-data audit before developing an adapter or replay.

## Scope and boundaries

- `cyber_record` can construct protobuf message classes dynamically from
  descriptors embedded in a record; generated Apollo Python message packages
  are not required.
- The embedded descriptor is authoritative for payload decoding. A matching
  Apollo `.proto` revision is a separate semantic cross-check.
- Metadata and bounded samples prove only that the inspected records and
  schemas can be read. They do not prove field meaning, clock synchronization,
  frame calibration, data quality, localization accuracy, or vehicle
  readiness.
- Do not mutate source records, print full image/point-cloud payloads, or use
  `cyber_record echo` on high-bandwidth sensor topics as a routine schema
  probe.
- Install the reader in an isolated Python target/environment. Do not alter
  shared protobuf or Apollo Python dependencies to satisfy the utility.

## Prerequisites

- Use an environment with Python and access to the record files.
- Confirm source records will remain read-only.
- Choose bounded segment, topic, and (if needed) nanosecond time-window scope.

## Procedure

1. Inspect segment paths and file sizes without opening payloads. Keep records
   in their mounted data location rather than copying large files into the
   source checkout.
2. Install the verified reader into a temporary target directory, not shared
   site-packages:

   ```bash
   python3 -m pip install --target /tmp/cyber_record_py cyber_record==0.1.13
   ```

   Run Python with `PYTHONPATH=/tmp/cyber_record_py`. If `venv` is unavailable,
   `pip --target` avoids installing operating-system packages. Check
   compatibility before any shared install; stop if installation reports an
   unresolved dependency conflict.
3. Read record metadata and channel indexes without decoding every message:

   ```python
   from cyber_record.record import Record

   with Record(record_path) as record:
       print(record.version, record.size, record.get_message_count())
       print(record.get_start_time(), record.get_end_time())
       for channel in record.get_channel_cache():
           print(channel.name, channel.message_type, channel.message_number)
   ```

4. Decode a bounded sample for each required topic using
   `Record.read_messages(topics=..., start_time=..., end_time=...)`. Optional
   time bounds are nanoseconds. Read the dynamic message's `DESCRIPTOR` for
   field names, numbers, scalar/message types, and cardinality. Use
   `ListFields()` only to establish which fields are populated in that sample;
   do not dump raw point/image values.
5. Map record message types to the exact Apollo `.proto` source revision when
   known. Compare names, field numbers, nested types, and comments; report
   embedded-schema facts separately from inferred runtime semantics.
6. Record inspected filenames, byte sizes, metadata counts, raw time bounds,
   per-channel types/counts, source schema revision, sample coverage, and
   unresolved data semantics. Do not copy raw sensor payloads into reports.
7. Remove only temporary package targets or scratch files created for this
   inspection. Never remove source records or unrelated temporary paths.

## Acceptance

- Each inspected segment opens and reports record version, byte size, time
  bounds, message count, and channel metadata.
- Embedded descriptors load and a bounded message sample decodes for every
  required active channel.
- Reported schema facts are distinguishable from inferred field semantics.
- Source records remain unchanged; no unrequested full extraction or replay
  was performed.

## Failure handling

- Stop on the first record open, descriptor, or sample-decode failure.
  Preserve the failing filename, topic, exception, and whether metadata
  parsing succeeded. Do not attempt index recovery or write operations without
  approval.
- Stop if package installation changes shared dependencies or reports an
  unresolved incompatibility. Prefer an isolated target; do not blindly
  upgrade protobuf or install system packages.
- A topic name is not proof of message semantics. Confirm producer, frame,
  origin, clock, and reset contracts before mapping data into an estimator.

## Validation target

Schema inspection is V1 evidence. Promote data to algorithm replay only after
its payload layout, measurement time, frames/extrinsics, units, and source
quality gates have been independently reviewed.

## Reference

The reader API and package pin were verified against
`daohu527/cyber-record`, `cyber_record==0.1.13`. Re-verify these details when
the package or Python runtime changes.
