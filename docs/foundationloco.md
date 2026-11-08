# FoundationLoco mode

The normal input map selects `foundationloco` with R1+Down and `asap_cr7` with
R1+Up. CR7 completion requests Foundation through a new Preparing transaction,
clears velocity output, and waits for stick neutral followed by new movement.
`asap_loco` remains an explicit API/web action. Startup stays Disarmed.

Align/Hold use the SDK's locked Foundation 29-joint pose and PD gains.
`g1_deployment_v1` selects gains from the actual target's producing model;
ASAP gains are unchanged. A cached handover keeps its original deadline and
producer, and SOURCE_CONTINUATION is bound to the preceding producing model.
Hold-to-either-locomotion requests `g1_startup_v1`; running policy switches
request `g1_direct_v1`. MC owns the existing 10 observe + 10 interpolation callbacks.

Foundation input defaults are independent axes: vx ±2m/s, vy ±2m/s, yaw ±1rad/s.
`motion.policy_overrides.foundationloco.velocity_axes` configures them. There is
no planar vector clamp. The hub selects the requested policy's profile before
polling and resynchronizes after a mode change before publishing its first frame.
Height actions are ignored and advertised unavailable in Foundation/Preparing-to-Foundation;
legacy input scales and height controls are retained.

Direct torso data must be available to enter Foundation. Preparing has a finite
policy timeout, including before MC discovery; active production and the final
SDK write recheck the torso receive age/skew even with relaxed simulation deadlines.
There is no pelvis/FK/policy fallback. Torso diagnostics report source, mount,
receive sequence, age, skew and configured limits. The downstream actuator limits
remain distinct from the training model's gain/action contract.
