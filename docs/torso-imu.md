# Direct torso IMU transport

ENV subscribes to the official HG `rt/secondary_imu` alongside `rt/lowstate`.
The SDK v4 `torso_imu` field preserves the direct measurement and its original
receive stamp. The existing pelvis `imu` field and legacy policy contract remain
unchanged. The simulator places `secondary_imu` on `torso_link` at
`[-0.03959, -0.00224, 0.14792]` metres, with axes identical to the torso body.
Its motor sensor layout and primary IMU remain in their existing order.

Each accepted lowstate freezes the latest secondary reception. Publishing a
state computes age from the original monotonic reception; it does not update
that acquisition or nested stamp. Duplicate lowstate ticks do not create a new
state generation. The same torso reception sequence may appear in several new
joint states. A backwards SDK tick clears the cached torso reception, without
inventing a new policy or sensor epoch. Malformed secondary packets invalidate
only the optional torso sensor and use a separate diagnostic counter.

Both installed mode YAMLs configure these inclusive receive-time bounds under
`guards`:

```yaml
torso_imu_max_age_ms: 20
torso_joint_max_skew_ms: 10
```

These are receive-time checks, not hardware timestamps or proof that both packets
came from one physics step. The SDK frame reports the budgets and measured
nanosecond age/skew. MC must add its local hold duration to the reported age.
Diagnostic `anakin_env/torso_imu` reports source, frame, sequence, age, skew,
budgets and invalid reception count.

FoundationLoco manual admission requires valid direct torso data. Preparation
waits for valid data only within `policy_timeout_ms`, including non-strict sim;
an active FoundationLoco producer loses permission and faults when torso data
expires. The actual selected FoundationLoco target is rechecked at the final
SDK writer boundary, including a retained FoundationLoco handover target. Legacy
producers do not inherit this optional-sensor requirement. Full FoundationLoco
FSM reachability is verified with mode registration; the standalone
`torso_imu_contracts` test covers production decoder/pairing/assembly and shared
consumer admission without claiming a running policy or physical execution.
