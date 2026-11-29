# Reachable travel, angle projections and steering response

## Governing quantities

The chassis-fixed rig uses SAE +X forward, +Y right and +Z down. Upward wheel bump b and rightward rack travel r are measured in mm from the entered assembly. Joint centers belong to rigid bodies. An actuator stroke limit is the measured installed eye-to-eye length at its stop. A strut has a positive oriented separation (T − B)·Rk₀ where k₀ points from the original bottom to the top. The lower mount passing through the top would reverse the oriented segment. Rigid link closure alone also admits disconnected assemblies. Following travel from neutral requires an interval or continuation check for the assembly and any declared travel limits.

The combined sweep is one user-defined straight path from neutral in the wheel-bump/rack plane. For signed rack gain a, command r = a b on each steered axle. A fixed rack has r = 0. The tangent per mm of bump solves the same Jacobian with db/dq = 1 and dr/dq = a. Each end of the sweep must respect the declared steering stroke. Enter a to define the path. This slope describes a rig experiment, independent of the damper/wheel motion ratio.

For an outward unit spindle n and side s = −1 on the left or +1 on the right, the existing spindle inclination is atan2(nz, hypot(nx,ny)). Front-view camber is atan2(nz, s ny), with derivative s(ny n′z − nz n′y)/(ny²+nz²). The projection is singular when both its components vanish. At steer the two angle definitions can differ. If I is the axis intersection at the support height and Q the tire support point, mechanical trail is (I − Q)·forward and signed lateral offset is (Q − I)·outward. Forward and outward follow the horizontal wheel heading. The unsigned distance ‖I − Q‖ is the hypotenuse of these components. The physical kingpin direction requires the two ball joints, or the lower ball joint and upper strut bearing. Projecting this line gives caster and KPI independently of tire alignment.

A translation has no unique finite screw axis. For a characteristic upright length L (from its marker spread), RMS marker speed V and angular velocity ω, ‖ω‖ L / V measures how well rotation can be distinguished from translation. A computed axis that divides by unresolvable angular speed must be marked unavailable together with dependent spatial constructions.

## Rack-response axes

Each solved pose has a rack tangent Tᵣ per mm rack with bump held fixed, and a local bump tangent Tᵦ per mm bump at fixed rack. A tangent is the pair (v at wheel center, ω). For held damper compression c, differentiating dc = cᵣ dr + cᵦ db = 0 gives the response Tᵣ − (cᵣ/cᵦ) Tᵦ. Holding compression and holding installed damper length are equivalent because their sum is its static length. A singular or unresolved cᵦ, a missing actuator or a fixed rack makes the applicable response unavailable. This differential construction describes the local mechanism. A finite damper stop is checked separately along the commanded path. Applying the rack tangent does not change the sweep's chosen driver.

For observable ω the screw axis has direction ω/‖ω‖, a point A = C + (ω × v)/‖ω‖², and pitch h = (ω·v)/‖ω‖² in mm/rad. Extract physical-axis and response-axis channels separately. The latter report their hold in the channel name. A wishbone-carried direct damper with nonzero travel derivative provides a check: holding its length locks the carrier arm locally, and the resulting regular steering rotation must go through both ball joints with zero screw pitch. A five-link upright has no equivalent fixed pair of physical ball joints. No adjustment to a shim stack or thread length is inferred from the entered spindle angles.

## Reference evidence

McCleery's Parts I–III supply a combined sweep, a front-view camber convention, distinction between wheel-axis ground offset and ground distance, and steering sensitivity with a declared held coordinate. The actual chassis/axle frames and length units must be mapped before comparing numbers. [Part I](https://nickmccleery.com/posts/11-suspension-kinematic-simulation/#cli-tools-and-visualisation) · [Part II](https://nickmccleery.com/posts/12-suspension-kinematic-simulation-part-2/) · [Part III](https://nickmccleery.com/posts/13-suspension-kinematic-simulation-part-3/#isolating-the-steer-response)

Rowe's *MECH 410D Term Project Report*, printed pp. 15–18 (PDF 16–19), uses joint residuals and compares front camber and toe under matched prescribed conditions. Milliken & Milliken §17.5 p. 633, Fig. 17.22 (PDF 336) distinguishes the upper strut bearing from the strut shaft line. §19.1 pp. 710–711, Fig. 19.1 (PDF 375), and Gillespie ch. 8 p. 283 (PDF 299) and appendix p. 385 (PDF 401) identify the importance of projection plane and sign. The mathematical basis, rig references and limiting cases are documented in the [corner derivation](KINEMATICS-SOLVER.md) and [reference comparison](KINEMATICS-REFERENCE-REVIEW.md).

## Reproduce the published geometry and channel comparison

From the repository root, run the following with the backend Python environment active. The checker uses curl to download three text files from Suspension Explorer Core commit `3af409734a4abe00ab7b9af71093e33c1ee496b6`. For an offline run, pass `--fixture-dir /path/to/tests/data` from a checkout of that commit. Both modes verify the three SHA-256 digests below and check the input digests embedded in the output CSV. [Pinned upstream fixture directory](https://github.com/suspension-explorer/suspension-explorer-core/tree/3af409734a4abe00ab7b9af71093e33c1ee496b6/tests/data)

```sh
python backend/tests/compare_reference_sweep.py
```

| Source relative to upstream `tests/data/` | SHA-256 |
| --- | --- |
| `geometry.yaml` | `5944617f6e6daaccb8b51e712434486fc1ec3fbcc88a93a676b54a97bc62ba2f` |
| `sweep.yaml` | `c54e0721a10e2c03eefbe245bdb4927393fbeb7d6c0e51949e8a8202b2885621` |
| `e2e/output.csv` | `f5fcf08a6f1f7ebddeb74b1d7b6abc785f76fb5e2ceccb919e8978328302420a` |

The checker extracts the left double-wishbone design points and maps each upstream position `(x, y, z)` to Studio `(x, −y, −z)` in mm. The zero wheel offset places the wheel center at the outboard axle marker. The two axle markers specify the static spindle direction. The tire diameter is 13 × 25.4 + 2 × 270 × 0.55 = 627.2 mm. Both entered shim stacks are 30 mm. To submit the reference corner through the full Studio request schema, the checker duplicates it at the rear with a fixed rack and places a passive length monitor along the lower fore wishbone leg. Only the front-left geometry and listed channels enter the comparison. The fixture provides no damper travel benchmark.

The source prescribes 41 wheel/rack target pairs spanning −40 to +120 mm upward wheel travel. In Studio coordinates the rack command is r = 20 − b/2 mm. This line misses the neutral command (0, 0). Each target is therefore reached along its own straight path from neutral. The code compares the published endpoint configurations. Of the 41 rows, 36 fall inside Studio's ±100 mm bump envelope. The five positions from +104 to +120 mm are explicitly excluded. The checker verifies the source targets and convergence flags for all 41 rows.

| Exported front-left quantity | Maximum absolute difference | RMS difference |
| --- | ---: | ---: |
| Upper/lower ball joints, outer tie rod, wheel center, Euclidean error over 144 marker positions | 1.829 × 10⁻⁶ mm | 1.436 × 10⁻⁶ mm |
| Chassis front-view camber | 1.748 × 10⁻⁷ deg | 1.154 × 10⁻⁷ deg |
| Toe-in | 2.171 × 10⁻⁷ deg | 1.645 × 10⁻⁷ deg |
| Caster | 2.111 × 10⁻⁸ deg | 1.708 × 10⁻⁸ deg |
| Kingpin inclination | 1.514 × 10⁻⁷ deg | 1.078 × 10⁻⁷ deg |
| Signed lateral ground offset | 1.888 × 10⁻⁶ mm | 1.880 × 10⁻⁶ mm |
| Mechanical trail | 5.265 × 10⁻⁷ mm | 3.281 × 10⁻⁷ mm |
| Ground separation magnitude | 1.890 × 10⁻⁶ mm | 1.680 × 10⁻⁶ mm |

The checker reads the dashboard channel `front.left.camberFrontView` directly. A maximum error above 5 × 10⁻⁶ mm or 10⁻⁶ deg fails this regression. These tolerances apply to this pinned numerical comparison. Agreement verifies a second implementation of this geometry and these channel definitions. A measured CR26 rig sweep is still required to quantify physical prediction error.
