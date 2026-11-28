# EXP_FEEDBACK_V1 · Phase 1.5

## Drive audit and preregistration

The historical audit used all 123 Phase 1 A traces that reached contact. During samples commanded at at least 0.195 m/s and loaded to at least 500 N axial resistance, the median X-speed tracking error was +0.00000015 m/s. The maximum logged axial resistance was 1,238 N, and 1,115 N occurred while tracking the near-0.20 m/s command within 0.01 m/s. This demonstrates push under the 0.5–1.0 kN insertion loads. A maximum drawbar force cannot be identified from those traces. The Ackermann controller commands rear axle velocity, with a ±2.0 m/s speed limit and ±1.0 m/s² acceleration limit. The driven joints have no configured finite effort limit. Wheel traction saturation and wheel torque were not separately instrumented in Phase 1, and the speed traces show no drive saturation under the observed insertion loads. A real tractor force limit would need a measured drawbar curve for the tractor and surface. [Drive plot](figures/phase1_5_drive.png) · [Repository drive model](../../docs/physics_parameters.md) · [Gazebo Ackermann documentation](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1AckermannSteering.html)

### Race estimate

Use corrected R from Phase 1. Predict bale acceleration as max(0, (R cos θ − μ_g(mg − R sin θ))/m). A tractor advancing at constant nominal speed v then gains relative depth v·t − a·t²/2. Compare its maximum before the bale travels 0.60 m with 0.60 m target depth. This idealization uses the speed cap through the race, and has no terminal braking, variation in load, velocity dependence or lift check.

A tip-up angle directs an axial force component upward on the bale, which reduces ground normal and ground hold. Tip-down raises ground normal and improves the axial-only hold estimate. Either sign can also load the passage walls if the physical fork trajectory departs from the passage axis. The resulting added axial friction is bounded by 0.40 times the added wall-normal load plus any change in confinement. The ground gets only μ_g times its normal gain. Consequently tip-down is predicted to help in the axial-only estimate, but it can hurt overall if the induced wall load overwhelms that gain. The CSV records the angle-induced axial ground-normal projection and uses zero incremental wall load as an explicit screening assumption. [Pre-run predictions](figures/phase1_5_predictions.csv)

### Execution rules

Use nominal angle plus the original pitch perturbation and retain the other Phase 1 perturbations, initial half-height and seed pairing. Both hydraulic valves return to neutral through contact and insertion. The 0.20 m/s controller and nominal 0° baseline use the original Phase 1 profile. The faster commands require extra run-up and use a terminal deceleration bound at the existing drive acceleration limit. The world, material, contact and drive configurations otherwise follow Phase 1. The physical speed is measured from the tractor's world X, including braking. Compare both depth-before-push and the complete lift-and-hold outcome. A condition passes with at least three of five.

The three sweep tables reference 285 run slots. Reusing the same matched treatment within multiple sweeps leaves 230 unique run rows, including 25 original Phase 1 A baselines and **205 new runs**. Original baseline errors, if any, retain their slots. The higher-speed controller, force diagnosis and readiness handshake are experimental and scoped to the feedback runner.

<!-- PHASE15_RESULTS -->
