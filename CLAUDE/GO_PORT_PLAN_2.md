# Go port plan 2 — .NET `b2d1c46..18d59fc`

Second sync of the Go engine with the .NET BallisticCalculator. The previous sync
(`GO_PORT_PLAN.md`, `CHANGES_TO_PORT.md`) covered `f3b62f8..b2d1c46`. This one covers
`b2d1c46..18d59fc` (2026‑07‑19 .. 2026‑11, .NET 1.1.10 .. 1.1.13).

## Triage

| # | .NET change (commit) | Go before | Action |
|---|---|---|---|
| 1 | Midpoint RK2 integrator, default; 1 m default step; Euler selectable (`0698911`) | Euler only, 0.1 m | **Port** |
| 2 | Shorten the sub-step that crosses an output range; 1 mm emit epsilon (`0698911`) | row may be emitted up to one step late | **Port** |
| 3 | `dt = step / vx` (Go: `step / |v_air|`) | differs | **Port together with #2** |
| 4 | `CalculateZeroParameters` (Newton solve over the full trajectory, vertical + horizontal); `ZeroWindageAdjustment`, `ShotDrop/WindageAdjustment`, `Apply`, `ZeroingParameters.HorizontalOffset` (`0698911`, `dc105a3`) | `SightAngle`, vertical only, no offsets | **Port**; keep `SightAngle` as a deprecated wrapper |
| 5 | Aerodynamic jump, Litz Eq 5.4, first wind zone (`eefd544`, `1bcc285`) | none | **Port** |
| 6 | `TrajectoryPoint.GyroscopicStability = Sg0·(v0/v)^1.25` (`1bcc285`) | none | **Port** |
| 7 | Guards: BC finite > 0, non-finite velocity, rx not advancing, `vx < minVelocity`, tick floor (`2fa8037`, `fec2cfb`, `dc105a3`) | none | **Port** except the TimeSpan tick floor (Go has no tick quantization) |
| 8 | Multi-BC curve on the drg scale: `Cd = Cd_base/BC(M)·SD`, run with FF 1 (`d620e79`) | `Cd_base/BC`, run with BC 1.0 | **Port** |
| 9 | .drg header fields 5–6 (bullet length, source) (`eee3592`) | ignored | **Port read and write** (write needed for RadarDragTableFactory output) |
| 10 | `Atmosphere.DensityAltitude` (`686f7df`) | none | **Port** |
| 11 | Atmosphere density from sea-level pressure; ICAO humidity→base altitude bug | no such paths in Go | N/A |
| 12 | `Lazy<T>` drag tables | package vars | N/A |
| 13 | Drag-node clamp outside a custom table's Mach range | binary search clamps | N/A |
| 14 | BC text parser, `==` operators | no parser | N/A |
| 15 | Tools | none | `BarrelTwist`, `MovingTargetLead`, `PointBlankRange`, `BallisticCoefficientConverter`, `RadarDragTableFactory`; `HitProbability` deferred |
| 16 | Reticle, serialization, docs, skills | n/a | Skip |

## Decisions (2026‑12‑12)

1. Zeroing: add `CalculateZeroParameters`; keep `SightAngle` as a deprecated wrapper.
2. Errors: add an error-returning trajectory method; keep `Trajectory` as is.
3. Default integrator: RK2 with a 1 m maximum step, as in .NET.
4. Tools: the five deterministic ones; `HitProbability` later/optional.
5. `.drg` write: now in scope — needed once RadarDragTableFactory exists (user, 2026‑12‑12).

## Pitfalls

- `getCalculationStep` floors by `log10` in the unit of the output step in .NET (yards for a yard
  step); Go did it in feet, which makes the derived step 10× different. Compute in the step's unit.
- .NET constants are in metres (1 mm emit epsilon, 0.05 m zero-impact match); Go integrates in feet.
- .NET test tolerances did not change with RK2, and the g1/g7/coriolis data is unchanged, so the
  existing `TestTrajectoryTemplates` / `TestCoriolisTrajectory` are the acceptance gate.

## Workstreams

1. Integrator: step unit fix, `dt` from `vx`, range clamp, RK2 + Euler option, new default step.
2. Guards and typed errors (`TrajectoryCannotBeCalculated`, `ZeroRangeCantBeReached`).
3. Zeroing: `CalculateZeroParameters`, adjustments on `ShotParameters`, offsets on `ZeroInfo`.
4. Aero jump + downrange Sg.
5. drg: new scale for `BuildDrgDragTable`, header fields 5–6, `.drg` write (CFM header, round-trip).
6. `DensityAltitude`.
7. New reference data: `ref_g5/g6/gi/ra4`, `warner_*`, Exbal.
8. Tools.
9. Record the sync range, `go build/vet/test`, linters.

## Found during the sync (not in the .NET diff)

Running the same inputs through a .NET harness and a Go harness side by side exposed two long-standing
Go↔.NET differences that the previous sync missed. Both are fixed; Go now matches .NET to ~0.01 in
at 1000 yd for both integrators.

1. **Drag-curve node selection.** .NET walks its cached drag node to the node *at or below* the Mach
   (`node.Mach <= mach < next.Mach`) on every evaluation; Go's `CalculateByCurve` used the *nearest*
   node. The previous sync marked §1.2 (bidirectional walk) N/A because Go has no cached node, but the
   polynomial selection rule itself differed. `CalculateByCurve` now uses the floor node, clamped.
2. **Atmosphere at altitude.** Go's `getDensityFactorAndMachForAltitude` returned the base density and
   speed of sound within 30 ft of the base altitude; .NET always recalculates. The shortcut is removed.
   It showed up on high-drop shots (RA4 .22 LR: 0.075 MOA at 1000 yd).

Also: `CreateICAOAtmosphere` now uses the SI barometric model like .NET (was the imperial formula), and
the GI drag table, which Go never had, was added (`DragTableGI`).

## Outcome (2026-12-12)

All workstreams done except the optional Hornady 4DOF aero-jump acceptance test (needs the
`b1_eldx_wind_twist` / `bc_eldx` resources; the structural aero-jump tests and the side-by-side .NET
comparison cover the formula). `go vet`, `go test ./...` and staticcheck (`_staticcheck.sh` checks) are
clean, and so is golangci-lint (`_lint.sh`).

### Linter (2026-12-12)
golangci-lint v1.64.8 is installed in WSL (`~/go/bin`). `_lint.sh` was updated for it: `--deadline` →
`--timeout`; the removed linters `deadcode`/`structcheck`/`varcheck` → `unused`, `golint` → `revive`,
`megacheck` → `gosimple` + `staticcheck`, `interfacer` dropped. To make it pass: `gofmt` over the whole
module (Go 1.19+ doc-comment style; `TrajectoryCalculator.go` and `go_ballisticcalc_test.go` went from
CRLF to LF, the test file also from spaces to tabs), `ReadDrgDragTable` header parsing split out,
two test parsers split, small prealloc/unparam fixes, and `//nolint` with a reason on
`Calculate` (gocognit, gocyclo — one hot-path function on purpose, as in .NET) and on the GS/GI
tables (dupl — tabulated data).

Validation: a .NET harness and a Go harness were run on the final code with the same inputs (G1 10° up;
RA4 .22 LR; G7 at 1500 ft with twist, aero jump, two wind zones, 5° shot angle, 2° cant, Coriolis and the
windage zero; G1 Euler 0.1 m). Go matches .NET to ≤0.01 in of drop and ≤0.01 fps at
1000–1500 yd for both integrators. Ported .NET acceptance tests pass at the .NET tolerances: trajectory
templates, Coriolis, zeroing, sight adjustments, standard tables (RA4/GI/G5/G6), drg, Warner radar
reports, Exbal multi-BC, tools.

### API changes for Go users

Additions: `Calculate` (error-returning trajectory), `CalculateZeroParameters[WithOptions]`,
`ZeroCalculatedParameters`, `ZeroingOptions`, `ShotParameters.Apply/WithShotAdjustments` and the
adjustment getters, `ZeroInfo.WithOffsets/VerticalOffset/HorizontalOffset`, `SetIntegrator`
(`IntegratorMidpointRK2`, `IntegratorEuler`), `TrajectoryData.GyroscopicStability`,
`Atmosphere.Density/DensityAltitude`, `DragTableGI`, `CreateTimespan`, `TrajectoryCannotBeCalculatedError`,
`ZeroRangeCantBeReachedError`, drg (`CreateDrgDragTableWithMetadata`, `Write`, `Save`,
`CreateProjectile`, `FormFactorBallisticCoefficient`, `DragCoefficient`, `BulletLength`, `Source`,
`WithBulletLength`, `WithSource`), tools (`ConvertBallisticCoefficient[AtVelocity]`,
`CalculateStability`, `RecommendedTwist`, `RecommendTwist[Default]`, `MovingTargetLead*`,
`AnalyzePointBlankRange`, `CreateRadarReading`, `CreateRadarDragTable`).

Breaking / behavior changes:
- `BuildDrgDragTable(name, weight, diameter, baseTable, bcCurve)`: weight and diameter are now required
  and the curve is on the physical (drg) scale — run it with a form factor of one
  (`table.CreateProjectile()`), not BC 1.0.
- `ReadDrgDragTable` is strict like .NET: the header needs at least 4 fields and a numeric weight and
  diameter; an unparsable data point is an error.
- `SightAngle` is a deprecated wrapper over `CalculateZeroParameters`: it now honours the zero info's
  ammunition/atmosphere and returns 0 when the zero cannot be found.
- Default calculator: RK2 with a 1 m maximum step (was Euler 0.1 m); output rows land exactly on the
  requested distances.
- Numbers shift slightly (well inside the test tolerances): floor-node drag lookup, no 30 ft
  atmosphere shortcut, SI `CreateICAOAtmosphere`, multi-zone wind switches on the horizontal distance
  (as .NET) instead of the slant one.
