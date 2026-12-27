UMR C++ runtime port
===================

Based on hanyang9/UMR commit d1cdaedaf67a827198da71c5fa831f48b2e51f91,
MIT license. The upstream URL, revision and checksums are in ../umr/SOURCE.json.

This library implements the sequential body-surface GN/conic solver, triangle
normal transport, joint ranges, local-pose L2 step bound, joint temporal costs,
ground height/anchor costs and source self-contact clearance. Robot floor
inequalities use upstream's default surface_slots_all mode (up to 128 surface
points within 5 cm of the floor). Constraining multiple foot points avoids the
two-pose cycle caused by alternating closest collision witnesses during GN.
SMPL-H regions are adapted from neutral-template skin weights; they are not
SMPL-X segmentation indices. The source model remains external licensed data.

This is the PICO/body deployment scope, with flat ground enabled by default.
Optional flat_ground_constraints=false removes all z=0 contact height costs,
anchors, floor inequalities and nonlinear root lifting together. XYZ surface
tracking, joint ranges, self-contact and temporal objectives remain active.
This mode has no terrain geometry or replacement foot-contact estimator; it
allows motion below the original floor. The adapter retains initial alignment
and source-to-robot scaling, without estimating a moving support plane.
HSI/HOI object tracking,
bidirectional offline trajectory selection and whole-clip LQR filtering are
not runtime features. The C++ retargeter is causal and retains source timing.
The pinned Python implementation remains the offline numerical reference.

The model forward pass includes all nonzero skin weights and pose blend shapes;
it is not the old viewer's four-influence skinning approximation. The base shape uses beta zero; the optional measured-arm adaptation is
described below. The C++ library has no ROS, Viewer or Python dependency.

Deployment adaptation: after each finite GN update, any collider-floor
penetration deeper than 1 micrometre is removed by the minimum upward root
translation (flat Z-up floor at z=0). This restores the nonlinear constraint;
the upstream Python loop only enforces its linearization. Local joint angles
and frame order are retained. The GN objective/Jacobian/conic step are compared
against upstream independently of this feasibility projection.

Optional template arm morphology: template_arm_scale (default 1.0, range
[1.0, 1.5]) scales the neutral SMPL-H upper arms and forearms in rest space.
The skeleton, skin and pose displacements deform together, retaining triangle
bindings, shoulder/body/leg positions and hand size. Scale 1.0 retains the
original numerical path. Runtime morphology reuses the correspondence assets.
The offline preparation tool can instead bake this deformation into a new
training template and export newly trained assets; runtime scale then stays 1.0.

Optional hand-floor exclusion: ignore_hand_floor_collision defaults to false.
When explicitly enabled, wrist-roll bodies and their descendants are excluded
from both surface floor inequalities and the nonlinear floor-clearance lift.
Other body colliders, joint limits and contact matching costs remain active.
This option does not enforce palm contact.

Optional measured-arm reconstruction: source_arm_positions defaults to false.
When enabled by the PICO adapter, six measured shoulder/elbow/wrist positions
replace their posed template joints. Minimal-swing rotations and axial bone
scaling adapt collar/upper-arm/forearm skin, retaining wrist rotations, finger
bone lengths, torso/leg joints and the original floor calibration. Triangle
bindings and transported normals use the adapted skin. This is a per-frame
measured skeleton adaptation, not a fixed-shape SMPL-H fit. No ground location,
contact labels or palm targets are inputs to this adaptation. The default
forward pass remains unchanged for upstream parity comparisons.

Optional measured-arm reach gain: source_arm_reach_scale defaults to 1.0
(range [1.0, 1.5]). A single gain scales both measured elbow/wrist vectors
relative to their own shoulders; shoulder locations and finger bone lengths
remain unchanged. This modifies the source, not the physical robot model.

Optional ignore_hand_ground_contact (default false) also excludes wrist/hand
surface slots from ground height and anchor costs. They do not consume the
ground-point budget or set the minimum used for other ground-contact weights.
The collision exclusion remains a separate option. Other body/foot slots retain
the original contact logic; no additional palm contact target is introduced.

Optional hand_point_cost_scale (default 1.0, positive) multiplies the existing
leftHand/rightHand XYZ surface costs equally, without changing other point
costs or any normal cost. It adds no palm/floor objective. The asset weights
remain intact; the multiplier is recorded in runtime metadata.

Optional preserve_base_pose (default false) in the PICO adapter runs a separate
original neutral-template solver with default Options and independent history.
Its root, legs and waist are fixed for the enhanced arm solve. Fixed-base solves
zero the first 21 velocity bounds and restore the baseline root and 15 joints;
constant floor inequalities are omitted, and nonlinear arm-floor violations
backtrack arm motion instead of lifting the root. Existing full-body/default
solves retain their original behavior. This option preserves the original
lower-body trajectory, but does not guarantee palm contact or dynamic tracking.

The project-specific `src/hybrid.cpp` solves SMPL pelvis/upper-body targets in
one coupled hip-bend coordinate plus 17 waist/arm coordinates. A pelvis-local
rotation about the validated coaxial hip-pitch hinges, with compensating root
translation and opposite hip rotations, preserves all downstream leg FK.
Other leg joints stay nominal. The reduced Jacobian uses the exact hinge
tangent; physical bounds, velocity bounds and nonlinear floor backtracking remain
active. The publication thread reapplies the bend scalar to its current Planner
frame. Mode entry transports upper targets with the current base; mode exit may
interpolate the baseline. Original `Solver::solve` and source parity stay separate.
