# Upper ball-joint camber shim

## Boundary conditions and derivation

The selected adjustment is a keyed, parallel spacer stack between the upper outboard ball-joint block and the main upright of a double wishbone. Two separated dowels (or equivalent locating features) register the two faces in-plane and fix their relative clocking. The lower wishbone holds the lower ball joint B fixed. Both upper-arm inboard pivots and the centered rack joint remain fixed. Both upper-arm leg lengths and the tie-rod length retain their entered values. The wheel center is free to change height during this setup operation.

McCleery Part II, “Shim solve concept: V2”, enumerates the four closure conditions, including two separated matching face datums and aligned normals. The difference of those two datum constraints fixes the in-plane baseline. Along with the normal it fixes the entire relative orientation. A change in stack thickness therefore gives a pure translation along the common normal *in the rotating upright frame*. The article's first construction keeps upper/lower ball-joint separation fixed and cannot generally satisfy these constraints. Milliken & Milliken, ch.17 §17.1 printed pp.608–609 (supplied PDF p.324), gives the equivalent two leg lengths for each ideal wishbone. Rowe, printed p.15 (supplied MECH 410D report, PDF p.16, Eq.14), compares coincident body datums to verify assembled closures. Its shock-position setup uses different boundary conditions. [McCleery, Part II](https://nickmccleery.com/posts/12-suspension-kinematic-simulation-part-2/#shim-solve-concept-v2) · [Project reference catalog](REFERENCES.md)

Let n be the unit left-axle design normal directed **from the ball-joint block toward the main upright**. Let d = fitted thickness − reference thickness, in mm. Let U and T be the design upper ball joint and outer tie joint; Q denotes any marker rigidly attached to the main upright. The three proper-rotation coordinates of the upright around B remain unknown. For rotation matrix R the assembled points are

    U' = B + R (U − B − d n)
    T' = B + R (T − B)
    Q' = B + R (Q − B)

The negative sign reflects moving from the upright back toward the block. To verify the two-datum construction, let D be *either* design datum on the upright face. Its matching block datum is D − t_ref n. The moved upright datum is B + R(D − B). The moved block datum is B + R(D − B − t_fitted n). Subtracting yields t_fitted R n. This holds for every face datum and preserves clocking and normal alignment. The upper joint moves with the block. The locations of particular dowels cancel from the reduced equations for this keyed geometry.

Let A₁,A₂ be the fixed upper-arm pivots and A₃ the centered rack anchor. Set P₁=P₂=U' and P₃=T'. With Lᵢ equal to each measured design length, solve three equations

    fᵢ = ||Pᵢ − Aᵢ|| − Lᵢ = 0.

Lengths and residuals use millimeters, all points are axle-local SAE +X forward, +Y right, +Z down. An infinitesimal spatial rotation gives dPᵢ = dθ × (Pᵢ − B). Each exact Jacobian row is (Pᵢ − B) × eᵢ in mm/rad, where eᵢ = (Pᵢ − Aᵢ)/||Pᵢ − Aᵢ||. The explicit thickness derivative is −eᵢ·R n for the first two rows and zero for the tie. Thus J dθ/dd = −∂f/∂d predicts the rotation as thickness varies. Multiplying finite rotations avoids Euler-angle gimbal lock. A physical toggle, a rank-deficient tie/arm arrangement or multiple assembly branches can still exist.

The sampled continuation starts at the entered reference assembly and follows the regular branch, refining a step on rank, predictor or convergence problems. Length residuals, rank and finite proper rotations are checked. The computation reports the last accepted and first unresolved thickness changes on failure. Its numerical guards provide local branch evidence. Manufacturing limits, ball-joint angular travel, intervening collisions, unkeyed slots, tapered shims and elastic deformation require additional information. A measured spindle orientation follows R; unknown alignment remains unknown. The as-fitted wheel center and installed damper length become the neutral references for subsequent travel sweeps. The unadjusted inputs remain available to repeat the setup computation.

## Numerical cross-check

A manufactured double-wishbone fixture prescribes the main upright rotation as 0.045 rad about the direction [0.8,0,0.6] and the upper arm rotation as 0.01 rad about its actual pivot line. The rack anchor lies on the perpendicular bisector of the predicted outer tie-joint chord, preserving its length independently. The design and predicted upper joint positions determine a thickness increment of 6.586006 mm and its signed normal. The setup solver recovered the prescribed rotation within a Frobenius matrix error of 1.61 × 10⁻¹⁴. Maximum link closure was 4.17 × 10⁻¹¹ mm over the sampled path. The test checks the positions of two separated mating datum pairs at each fitted thickness as well as both arm lengths, tie length and transported wheel center. Reverse installation, zero adjustment, coordinate translation and singular input are covered separately. These checks establish numerical behavior on the tested mechanisms. A surveyed, repeatable before-and-after shim adjustment is needed to verify a real axle. [Test fixture](../../backend/tests/test_camber_shim.py)
