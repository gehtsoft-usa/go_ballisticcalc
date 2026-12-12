package externalballistics_test

import (
	"math"
	"testing"

	externalballistics "github.com/gehtsoft-usa/go_ballisticcalc"
	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// netDefaultAtmosphere is the .NET engine's default atmosphere (new Atmosphere()): sea level,
// 29.95 inHg, 15 °C, 78 % humidity. The .NET reference values below are calculated with it.
func netDefaultAtmosphere() externalballistics.Atmosphere {
	a, _ := externalballistics.CreateAtmosphere(unit.MustCreateDistance(0, unit.DistanceMeter),
		unit.MustCreatePressure(29.95, unit.PressureInHg),
		unit.MustCreateTemperature(15, unit.TemperatureCelsius), 0.78)
	return a
}

// TestZeroParameters mirrors .NET TrajectoryCalculatorTest.Zero1
func TestZeroParameters(t *testing.T) {
	cases := []struct {
		bc         float64
		table      byte
		velocity   unit.Velocity
		zero       unit.Distance
		sightAngle float64 // MOA
	}{
		{0.365, externalballistics.DragTableG1, unit.MustCreateVelocity(2600, unit.VelocityFPS), unit.MustCreateDistance(100, unit.DistanceYard), 5.674},
		{0.365, externalballistics.DragTableG1, unit.MustCreateVelocity(2600, unit.VelocityFPS), unit.MustCreateDistance(25, unit.DistanceYard), 12.84},
		{0.365, externalballistics.DragTableG1, unit.MustCreateVelocity(2600, unit.VelocityFPS), unit.MustCreateDistance(375, unit.DistanceYard), 12.78},
		{0.47, externalballistics.DragTableG7, unit.MustCreateVelocity(725, unit.VelocityMPS), unit.MustCreateDistance(200, unit.DistanceMeter), 8.171},
	}
	calc := externalballistics.CreateTrajectoryCalculator()
	for _, c := range cases {
		bc, _ := externalballistics.CreateBallisticCoefficient(c.bc, c.table)
		ammo := externalballistics.CreateAmmunition(
			externalballistics.CreateProjectile(bc, unit.MustCreateWeight(69, unit.WeightGrain)), c.velocity)
		weapon := externalballistics.CreateWeapon(unit.MustCreateDistance(3.2, unit.DistanceInch),
			externalballistics.CreateZeroInfo(c.zero))
		zero, err := calc.CalculateZeroParameters(ammo, weapon, netDefaultAtmosphere())
		if err != nil {
			t.Fatalf("%v: %v", c.zero, err)
		}
		assertEqual(t, zero.ZeroDropAdjustment().In(unit.AngularMOA), c.sightAngle, 5e-2, "zero @"+c.zero.String())

		// the deprecated wrapper returns the same angle
		assertEqual(t, calc.SightAngle(ammo, weapon, netDefaultAtmosphere()).In(unit.AngularMOA),
			zero.ZeroDropAdjustment().In(unit.AngularMOA), 1e-12, "SightAngle wrapper")
	}
}

// TestZeroWithVerticalOffset mirrors .NET TrajectoryCalculatorTest.Zero_WithOffset
func TestZeroWithVerticalOffset(t *testing.T) {
	cases := []struct{ offsetIn, sightAngle float64 }{
		{0.0, 5.489}, {-2.0, 3.579}, {-0.5, 5.012}, {1.0, 6.444},
	}
	calc := externalballistics.CreateTrajectoryCalculator()
	bc, _ := externalballistics.CreateBallisticCoefficient(0.355, externalballistics.DragTableG1)
	ammo := externalballistics.CreateAmmunition(
		externalballistics.CreateProjectile(bc, unit.MustCreateWeight(69, unit.WeightGrain)),
		unit.MustCreateVelocity(2600, unit.VelocityFPS))
	for _, c := range cases {
		zeroInfo := externalballistics.CreateZeroInfo(unit.MustCreateDistance(100, unit.DistanceYard)).
			WithOffsets(unit.MustCreateDistance(c.offsetIn, unit.DistanceInch), unit.MustCreateDistance(0, unit.DistanceInch))
		weapon := externalballistics.CreateWeapon(unit.MustCreateDistance(3, unit.DistanceInch), zeroInfo)
		zero, err := calc.CalculateZeroParameters(ammo, weapon, netDefaultAtmosphere())
		if err != nil {
			t.Fatal(err)
		}
		assertEqual(t, zero.ZeroDropAdjustment().In(unit.AngularMOA), c.sightAngle, 5e-2, "zero with offset")
	}
}

// .308 168gr G7 configuration of the .NET ZeroParametersTest / SightAdjustmentTest
func zeroTestAmmo() externalballistics.Ammunition {
	bc, _ := externalballistics.CreateBallisticCoefficient(0.223, externalballistics.DragTableG7)
	projectile := externalballistics.CreateProjectileWithDimensions(bc,
		unit.MustCreateDistance(0.308, unit.DistanceInch),
		unit.MustCreateDistance(1.210, unit.DistanceInch),
		unit.MustCreateWeight(168, unit.WeightGrain))
	return externalballistics.CreateAmmunition(projectile, unit.MustCreateVelocity(2700, unit.VelocityFPS))
}

func zeroTestRifle(zeroYd float64, rifled bool) externalballistics.Weapon {
	zero := externalballistics.CreateZeroInfo(unit.MustCreateDistance(zeroYd, unit.DistanceYard))
	return zeroTestRifleWithZero(zero, rifled)
}

func zeroTestRifleWithZero(zero externalballistics.ZeroInfo, rifled bool) externalballistics.Weapon {
	sight := unit.MustCreateDistance(1.5, unit.DistanceInch)
	if rifled {
		return externalballistics.CreateWeaponWithTwist(sight, zero,
			externalballistics.CreateTwist(externalballistics.TwistRight, unit.MustCreateDistance(11, unit.DistanceInch)))
	}
	return externalballistics.CreateWeapon(sight, zero)
}

// impactAtZero runs the shot with the calculated zero applied and returns the point at the zero distance
func impactAtZero(t *testing.T, calc externalballistics.TrajectoryCalculator, ammo externalballistics.Ammunition,
	weapon externalballistics.Weapon, atmo externalballistics.Atmosphere, result externalballistics.ZeroCalculatedParameters,
	latitude *unit.Angular, wind []externalballistics.WindInfo) externalballistics.TrajectoryData {
	t.Helper()
	zd := weapon.Zero().ZeroDistance()
	zeroAngle := unit.MustCreateAngular(0, unit.AngularRadian)
	shot := externalballistics.CreateShotParameters(zeroAngle, zd, zd)
	if latitude != nil {
		shot = externalballistics.CreateShotParametersCoriolis(zeroAngle, zd, zd, zeroAngle, zeroAngle, zeroAngle, *latitude)
	}
	shot = shot.Apply(result)
	data, err := calc.Calculate(ammo, weapon, atmo, shot, wind)
	if err != nil {
		t.Fatal(err)
	}
	return data[len(data)-1]
}

func TestZeroPlainRifleZeroesVertically(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(100, false), netDefaultAtmosphere()
	result, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	if result.ZeroWindageAdjustment().In(unit.AngularMOA) != 0 {
		t.Errorf("no drift and no Coriolis => no horizontal correction, got %f", result.ZeroWindageAdjustment().In(unit.AngularMOA))
	}
	if result.ZeroDropAdjustment().In(unit.AngularMOA) <= 0 {
		t.Errorf("the barrel must be elevated to zero")
	}
	impact := impactAtZero(t, calc, ammo, weapon, atmo, result, nil, nil)
	assertEqual(t, impact.Drop().In(unit.DistanceInch), 0, 0.02, "drop at zero")
	assertEqual(t, impact.Windage().In(unit.DistanceInch), 0, 0.02, "windage at zero")
}

func TestZeroPutsImpactOnAim(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(200, true), netDefaultAtmosphere()
	result, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	impact := impactAtZero(t, calc, ammo, weapon, atmo, result, nil, nil)
	assertEqual(t, impact.Drop().In(unit.DistanceInch), 0, 0.02, "drop at zero")
	assertEqual(t, impact.Windage().In(unit.DistanceInch), 0, 0.02, "windage at zero")
}

func TestZeroRightTwistProducesLeftWindageCorrection(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	result, err := calc.CalculateZeroParameters(zeroTestAmmo(), zeroTestRifle(1000, true), netDefaultAtmosphere())
	if err != nil {
		t.Fatal(err)
	}
	if result.ZeroWindageAdjustment().In(unit.AngularMOA) <= 0 {
		t.Errorf("a left correction must counter the right drift, got %f MOA", result.ZeroWindageAdjustment().In(unit.AngularMOA))
	}
}

func TestZeroOffsetsLandAtRequestedOffset(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	zero := externalballistics.CreateZeroInfo(unit.MustCreateDistance(100, unit.DistanceYard)).
		WithOffsets(unit.MustCreateDistance(2, unit.DistanceInch), unit.MustCreateDistance(1, unit.DistanceInch))
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifleWithZero(zero, true), netDefaultAtmosphere()
	result, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	impact := impactAtZero(t, calc, ammo, weapon, atmo, result, nil, nil)
	assertEqual(t, impact.Drop().In(unit.DistanceInch), 2, 0.02, "drop at zero (2 in up)")
	assertEqual(t, impact.Windage().In(unit.DistanceInch), 1, 0.02, "windage at zero (1 in left)")
}

func TestZeroCoriolisAffectsWindageZero(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(1000, false), netDefaultAtmosphere()
	noLat, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	if noLat.ZeroWindageAdjustment().In(unit.AngularMOA) != 0 {
		t.Errorf("no drift, no latitude => no horizontal correction")
	}
	zeroAngle := unit.MustCreateAngular(0, unit.AngularRadian)
	latitude := unit.MustCreateAngular(60, unit.AngularDegree)
	shot := externalballistics.CreateShotParametersCoriolis(zeroAngle, weapon.Zero().ZeroDistance(), weapon.Zero().ZeroDistance(),
		zeroAngle, zeroAngle, zeroAngle, latitude)
	withLat, err := calc.CalculateZeroParametersWithOptions(ammo, weapon, atmo, externalballistics.ZeroingOptions{Shot: &shot})
	if err != nil {
		t.Fatal(err)
	}
	if withLat.ZeroWindageAdjustment().In(unit.AngularMOA) <= 0 {
		t.Errorf("Coriolis drifts right in the N hemisphere => a left correction is expected")
	}
	impact := impactAtZero(t, calc, ammo, weapon, atmo, withLat, &latitude, nil)
	assertEqual(t, impact.Windage().In(unit.DistanceInch), 0, 0.02, "windage at zero with Coriolis")
}

func TestZeroWithWind(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(300, true), netDefaultAtmosphere()
	wind := externalballistics.CreateOnlyWindInfo(unit.MustCreateVelocity(12, unit.VelocityMPH), unit.MustCreateAngular(90, unit.AngularDegree))

	windy, err := calc.CalculateZeroParametersWithOptions(ammo, weapon, atmo, externalballistics.ZeroingOptions{Wind: wind})
	if err != nil {
		t.Fatal(err)
	}
	impact := impactAtZero(t, calc, ammo, weapon, atmo, windy, nil, wind)
	assertEqual(t, impact.Drop().In(unit.DistanceInch), 0, 0.02, "drop at zero in wind")
	assertEqual(t, impact.Windage().In(unit.DistanceInch), 0, 0.02, "windage at zero in wind")

	calm, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	if !(windy.ZeroWindageAdjustment().In(unit.AngularMOA) < calm.ZeroWindageAdjustment().In(unit.AngularMOA)) {
		t.Errorf("a wind from the right pushes the impact left => the correction shifts right")
	}
}

func TestZeroUnreachableDistance(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	bc, _ := externalballistics.CreateBallisticCoefficient(0.02, externalballistics.DragTableG1)
	pellet := externalballistics.CreateAmmunition(
		externalballistics.CreateProjectile(bc, unit.MustCreateWeight(8, unit.WeightGrain)),
		unit.MustCreateVelocity(600, unit.VelocityFPS))
	_, err := calc.CalculateZeroParameters(pellet, zeroTestRifle(1000, false), netDefaultAtmosphere())
	if _, ok := err.(*externalballistics.ZeroRangeCantBeReachedError); !ok {
		t.Fatalf("expected *ZeroRangeCantBeReachedError, got %T %v", err, err)
	}
	if err.Error() == "" {
		t.Errorf("the error message must not be empty")
	}
	if calc.SightAngle(pellet, zeroTestRifle(1000, false), netDefaultAtmosphere()).In(unit.AngularRadian) != 0 {
		t.Errorf("the deprecated SightAngle returns a zero angle when the zero cannot be found")
	}
}

func TestUnusableBallisticCoefficient(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	weapon := zeroTestRifle(100, false)
	for _, value := range []float64{math.NaN(), math.Inf(1)} {
		bc, _ := externalballistics.CreateBallisticCoefficient(value, externalballistics.DragTableG1)
		ammo := externalballistics.CreateAmmunition(
			externalballistics.CreateProjectile(bc, unit.MustCreateWeight(168, unit.WeightGrain)),
			unit.MustCreateVelocity(2700, unit.VelocityFPS))
		shot := externalballistics.CreateShotParameters(unit.MustCreateAngular(10, unit.AngularMOA),
			unit.MustCreateDistance(1000, unit.DistanceYard), unit.MustCreateDistance(50, unit.DistanceYard))
		if _, err := calc.Calculate(ammo, weapon, netDefaultAtmosphere(), shot, nil); err == nil {
			t.Errorf("BC %v: Calculate must return an error", value)
		}
		_, err := calc.CalculateZeroParameters(ammo, weapon, netDefaultAtmosphere())
		if err == nil {
			t.Errorf("BC %v: CalculateZeroParameters must return an error", value)
		} else if _, ok := err.(*externalballistics.ZeroRangeCantBeReachedError); ok {
			t.Errorf("BC %v: an unusable BC is an argument error, not an unreachable zero", value)
		}
	}
}

// --- sight adjustments (.NET SightAdjustmentTest) ---

func sightAdjustmentShot(zeroDrop unit.Angular) externalballistics.ShotParameters {
	return externalballistics.CreateShotParameters(zeroDrop,
		unit.MustCreateDistance(800, unit.DistanceYard), unit.MustCreateDistance(50, unit.DistanceYard))
}

func pointAt(t *testing.T, data []externalballistics.TrajectoryData, yards float64) externalballistics.TrajectoryData {
	t.Helper()
	for _, p := range data {
		if math.Abs(p.TravelledDistance().In(unit.DistanceYard)-yards) < 0.5 {
			return p
		}
	}
	t.Fatalf("no point at %.0f yd", yards)
	return externalballistics.TrajectoryData{}
}

func moa(x float64) unit.Angular {
	return unit.MustCreateAngular(x, unit.AngularMOA)
}

func TestShotWindageAdjustmentProducesEqualAngularWindage(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(100, true), netDefaultAtmosphere()
	zero, _ := calc.CalculateZeroParameters(ammo, weapon, atmo)
	baseShot := sightAdjustmentShot(zero.ZeroDropAdjustment())
	baseline := calc.Trajectory(ammo, weapon, atmo, baseShot, nil)
	adjusted := calc.Trajectory(ammo, weapon, atmo, baseShot.WithShotAdjustments(moa(0), moa(5)), nil)
	for _, yd := range []float64{100, 400, 800} {
		delta := pointAt(t, adjusted, yd).WindageAdjustment().In(unit.AngularMOA) - pointAt(t, baseline, yd).WindageAdjustment().In(unit.AngularMOA)
		assertEqual(t, delta, 5, 0.01, "windage delta")
	}
}

func TestPositiveWindageCorrectionCancelsRightDrift(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(100, true), netDefaultAtmosphere()
	zero, _ := calc.CalculateZeroParameters(ammo, weapon, atmo)
	baseShot := sightAdjustmentShot(zero.ZeroDropAdjustment())
	drift := pointAt(t, calc.Trajectory(ammo, weapon, atmo, baseShot, nil), 600).WindageAdjustment().In(unit.AngularMOA)
	if drift >= 0 {
		t.Fatalf("a right twist drifts right => negative windage, got %f", drift)
	}
	corrected := calc.Trajectory(ammo, weapon, atmo, baseShot.WithShotAdjustments(moa(0), moa(-drift)), nil)
	assertEqual(t, pointAt(t, corrected, 600).WindageAdjustment().In(unit.AngularMOA), 0, 0.05, "corrected windage")
}

func TestShotDropAdjustmentRaisesImpact(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(100, true), netDefaultAtmosphere()
	zero, _ := calc.CalculateZeroParameters(ammo, weapon, atmo)
	baseShot := sightAdjustmentShot(zero.ZeroDropAdjustment())
	baseline := calc.Trajectory(ammo, weapon, atmo, baseShot, nil)
	adjusted := calc.Trajectory(ammo, weapon, atmo, baseShot.WithShotAdjustments(moa(5), moa(0)), nil)
	delta := pointAt(t, adjusted, 500).DropAdjustment().In(unit.AngularMOA) - pointAt(t, baseline, 500).DropAdjustment().In(unit.AngularMOA)
	assertEqual(t, delta, 5, 0.15, "drop delta")
}

func TestAdjustmentsAccumulate(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(100, true), netDefaultAtmosphere()
	zero, _ := calc.CalculateZeroParameters(ammo, weapon, atmo)
	zeroMoa := zero.ZeroDropAdjustment().In(unit.AngularMOA)

	split := sightAdjustmentShot(moa(zeroMoa)).
		Apply(externalballistics.CreateZeroCalculatedParameters(moa(zeroMoa), moa(2))).
		WithShotAdjustments(moa(4), moa(3))
	combined := sightAdjustmentShot(moa(zeroMoa)).
		Apply(externalballistics.CreateZeroCalculatedParameters(moa(zeroMoa+4), moa(5)))
	a := calc.Trajectory(ammo, weapon, atmo, split, nil)
	b := calc.Trajectory(ammo, weapon, atmo, combined, nil)
	for i := range a {
		assertEqual(t, a[i].Drop().In(unit.DistanceInch), b[i].Drop().In(unit.DistanceInch), 1e-6, "drop")
		assertEqual(t, a[i].Windage().In(unit.DistanceInch), b[i].Windage().In(unit.DistanceInch), 1e-6, "windage")
	}
}

func TestApplyCopiesBothAdjustments(t *testing.T) {
	shot := sightAdjustmentShot(moa(0)).
		Apply(externalballistics.CreateZeroCalculatedParameters(moa(6.5), moa(-1.25)))
	assertEqual(t, shot.ZeroDropAdjustment().In(unit.AngularMOA), 6.5, 1e-12, "drop")
	assertEqual(t, shot.SightAngle().In(unit.AngularMOA), 6.5, 1e-12, "sight angle")
	assertEqual(t, shot.ZeroWindageAdjustment().In(unit.AngularMOA), -1.25, 1e-12, "windage")
}

// --- integration ---

// The range clamp must land every output row on the requested distance (within 1 mm), for a coarse
// output step too.
func TestRowsLandOnRequestedRange(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(100, false), netDefaultAtmosphere()
	zero, _ := calc.CalculateZeroParameters(ammo, weapon, atmo)
	for _, stepYd := range []float64{25, 100, 250} {
		shot := externalballistics.CreateShotParameters(zero.ZeroDropAdjustment(),
			unit.MustCreateDistance(1000, unit.DistanceYard), unit.MustCreateDistance(stepYd, unit.DistanceYard))
		data := calc.Trajectory(ammo, weapon, atmo, shot, nil)
		for i, p := range data {
			assertEqual(t, p.TravelledDistance().In(unit.DistanceMillimeter),
				unit.MustCreateDistance(float64(i)*stepYd, unit.DistanceYard).In(unit.DistanceMillimeter), 1.0, "row distance")
		}
	}
}

// The trajectory of a projectile whose horizontal velocity decays must end as a short table, not
// spin or reverse (.NET dc105a3).
func TestSlowProjectileEndsTrajectory(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	bc, _ := externalballistics.CreateBallisticCoefficient(0.02, externalballistics.DragTableG1)
	pellet := externalballistics.CreateAmmunition(
		externalballistics.CreateProjectile(bc, unit.MustCreateWeight(8, unit.WeightGrain)),
		unit.MustCreateVelocity(600, unit.VelocityFPS))
	shot := externalballistics.CreateShotParameters(unit.MustCreateAngular(30, unit.AngularDegree),
		unit.MustCreateDistance(1000, unit.DistanceYard), unit.MustCreateDistance(10, unit.DistanceYard))
	data, err := calc.Calculate(pellet, zeroTestRifle(100, false), netDefaultAtmosphere(), shot, nil)
	if err != nil {
		t.Fatal(err)
	}
	last := 0
	for i, p := range data {
		if p.Velocity().In(unit.VelocityFPS) > 0 {
			last = i
		}
	}
	if last == 0 || last == len(data)-1 {
		t.Errorf("expected a short table, the last calculated row is %d of %d", last, len(data))
	}
	for i := 1; i <= last; i++ {
		if !(data[i].TravelledDistance().In(unit.DistanceFoot) > data[i-1].TravelledDistance().In(unit.DistanceFoot)) {
			t.Fatalf("row %d does not move downrange", i)
		}
	}
}

// --- gyroscopic stability and aerodynamic jump ---

// .NET TrajectoryCalculatorTest.GyroscopicStabilityOutput
func TestGyroscopicStabilityOutput(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	atmo := netDefaultAtmosphere()
	bc, _ := externalballistics.CreateBallisticCoefficient(0.325, externalballistics.DragTableG7)
	zero := externalballistics.CreateZeroInfo(unit.MustCreateDistance(100, unit.DistanceYard))
	sight := unit.MustCreateDistance(2, unit.DistanceInch)

	full := externalballistics.CreateAmmunition(externalballistics.CreateProjectileWithDimensions(bc,
		unit.MustCreateDistance(0.308, unit.DistanceInch), unit.MustCreateDistance(1.630, unit.DistanceInch),
		unit.MustCreateWeight(220, unit.WeightGrain)), unit.MustCreateVelocity(2600, unit.VelocityFPS))
	rifled := externalballistics.CreateWeaponWithTwist(sight, zero,
		externalballistics.CreateTwist(externalballistics.TwistRight, unit.MustCreateDistance(7, unit.DistanceInch)))
	z, _ := calc.CalculateZeroParameters(full, rifled, atmo)
	data := calc.Trajectory(full, rifled, atmo, externalballistics.CreateShotParameters(z.ZeroDropAdjustment(),
		unit.MustCreateDistance(1000, unit.DistanceYard), unit.MustCreateDistance(100, unit.DistanceYard)), nil)
	if !data[0].HasGyroscopicStability() {
		t.Fatal("the stability must be calculated")
	}
	assertEqual(t, data[0].GyroscopicStability(), 2.78, 0.03, "muzzle Sg (Miller)")
	for i := 1; i < len(data); i++ {
		if data[i].GyroscopicStability() < data[i-1].GyroscopicStability() {
			t.Errorf("Sg must not decrease downrange (row %d)", i)
		}
	}

	bare := externalballistics.CreateAmmunition(externalballistics.CreateProjectile(bc,
		unit.MustCreateWeight(220, unit.WeightGrain)), unit.MustCreateVelocity(2600, unit.VelocityFPS))
	plain := externalballistics.CreateWeapon(sight, zero)
	z2, _ := calc.CalculateZeroParameters(bare, plain, atmo)
	data2 := calc.Trajectory(bare, plain, atmo, externalballistics.CreateShotParameters(z2.ZeroDropAdjustment(),
		unit.MustCreateDistance(1000, unit.DistanceYard), unit.MustCreateDistance(100, unit.DistanceYard)), nil)
	if data2[len(data2)-1].HasGyroscopicStability() {
		t.Errorf("no twist/dimensions => no stability")
	}
}

// aeroJumpMoaAt1000 returns the vertical difference (MOA at 1000 yd) between the same shot with the
// spin inputs (twist + bullet dimensions => aerodynamic jump modelled) and without them.
func aeroJumpMoaAt1000(t *testing.T, wind []externalballistics.WindInfo, twist byte) float64 {
	t.Helper()
	calc := externalballistics.CreateTrajectoryCalculator()
	atmo := netDefaultAtmosphere()
	bc, _ := externalballistics.CreateBallisticCoefficient(0.325, externalballistics.DragTableG7)
	weight := unit.MustCreateWeight(220, unit.WeightGrain)
	mv := unit.MustCreateVelocity(2600, unit.VelocityFPS)
	zero := externalballistics.CreateZeroInfo(unit.MustCreateDistance(100, unit.DistanceYard))
	sight := unit.MustCreateDistance(2, unit.DistanceInch)
	angle := unit.MustCreateAngular(5, unit.AngularMOA) // fixed: compare the shots, not the zeros

	shot := externalballistics.CreateShotParameters(angle, unit.MustCreateDistance(1000, unit.DistanceYard), unit.MustCreateDistance(100, unit.DistanceYard))
	on := calc.Trajectory(externalballistics.CreateAmmunition(externalballistics.CreateProjectileWithDimensions(bc,
		unit.MustCreateDistance(0.308, unit.DistanceInch), unit.MustCreateDistance(1.630, unit.DistanceInch), weight), mv),
		externalballistics.CreateWeaponWithTwist(sight, zero, externalballistics.CreateTwist(twist, unit.MustCreateDistance(7, unit.DistanceInch))),
		atmo, shot, wind)
	off := calc.Trajectory(externalballistics.CreateAmmunition(externalballistics.CreateProjectile(bc, weight), mv),
		externalballistics.CreateWeapon(sight, zero), atmo, shot, wind)
	diff := on[10].Drop().In(unit.DistanceInch) - off[10].Drop().In(unit.DistanceInch)
	return diff / 10.47 // inches at 1000 yd per MOA
}

func TestAerodynamicJumpStructuralProperties(t *testing.T) {
	wind := func(mph, deg float64) []externalballistics.WindInfo {
		return externalballistics.CreateOnlyWindInfo(unit.MustCreateVelocity(mph, unit.VelocityMPH), unit.MustCreateAngular(deg, unit.AngularDegree))
	}
	right20 := aeroJumpMoaAt1000(t, wind(20, 90), externalballistics.TwistRight)
	right10 := aeroJumpMoaAt1000(t, wind(10, 90), externalballistics.TwistRight)
	left20 := aeroJumpMoaAt1000(t, wind(20, 270), externalballistics.TwistRight)
	leftTwist20 := aeroJumpMoaAt1000(t, wind(20, 90), externalballistics.TwistLeft)
	head20 := aeroJumpMoaAt1000(t, wind(20, 0), externalballistics.TwistRight)

	if right20 <= 0 {
		t.Errorf("right twist + wind from the right => jump up, got %f", right20)
	}
	assertEqual(t, right10, right20/2, 0.01, "jump is linear in the crosswind")
	assertEqual(t, left20, -right20, 0.01, "wind from the left flips the sign")
	assertEqual(t, leftTwist20, -right20, 0.01, "a left twist flips the sign")
	assertEqual(t, head20, 0, 1e-6, "a pure head/tail wind has no jump")

	// Litz Eq 5.4 for this bullet: 220gr .308 1.630in, 1:7, 2600 fps, .NET default atmosphere
	tempF, presInHg := 59.0, 29.95
	tw, l := 7/0.308, 1.630/0.308
	sg := 30 * 220 / (tw * tw * 0.308 * 0.308 * 0.308 * l * (1 + l*l)) * math.Pow(2600/2800.0, 1.0/3.0) *
		((tempF + 460) / (59 + 460)) * (29.92 / presInHg)
	expected := (0.01*sg - 0.0024*l + 0.032) * 20
	assertEqual(t, right20, expected, 0.02, "jump magnitude matches Litz Eq 5.4")
}

func TestAerodynamicJumpUsesMuzzleWindZone(t *testing.T) {
	mph := func(x float64) unit.Velocity { return unit.MustCreateVelocity(x, unit.VelocityMPH) }
	deg90 := unit.MustCreateAngular(90, unit.AngularDegree)
	to200 := unit.MustCreateDistance(200, unit.DistanceYard)

	single := aeroJumpMoaAt1000(t, externalballistics.CreateOnlyWindInfo(mph(20), deg90), externalballistics.TwistRight)
	muzzleWindy := aeroJumpMoaAt1000(t, externalballistics.CreateWindInfo(
		externalballistics.AddWindInfo(to200, mph(20), deg90), externalballistics.AddWindInfo(to200, mph(0), deg90)), externalballistics.TwistRight)
	muzzleCalm := aeroJumpMoaAt1000(t, externalballistics.CreateWindInfo(
		externalballistics.AddWindInfo(to200, mph(0), deg90), externalballistics.AddWindInfo(to200, mph(20), deg90)), externalballistics.TwistRight)

	if single < 0.5 {
		t.Errorf("sanity: the jump must be sizable, got %f", single)
	}
	assertEqual(t, muzzleWindy, single, 0.005, "a downrange zone does not change the jump")
	assertEqual(t, muzzleCalm, 0, 1e-6, "no crosswind at the muzzle => no jump")
}

// --- atmosphere (.NET AtmosphereTest) ---

func TestDensityAltitudeOfStandardAtmosphereIsItsOwnAltitude(t *testing.T) {
	for _, feet := range []float64{0, 1000, 5000, 10000} {
		a := externalballistics.CreateICAOAtmosphere(unit.MustCreateDistance(feet, unit.DistanceFoot))
		assertEqual(t, a.DensityAltitude().In(unit.DistanceFoot), feet, 0.01, "density altitude of ICAO")
	}
}

func TestDensityAltitudeMatchesAPublishedValue(t *testing.T) {
	// published tables put a hot (30 °C) dry sea level day at about 1725 ft of density altitude
	a, _ := externalballistics.CreateAtmosphere(unit.MustCreateDistance(0, unit.DistanceFoot),
		unit.MustCreatePressure(29.92, unit.PressureInHg), unit.MustCreateTemperature(30, unit.TemperatureCelsius), 0)
	assertEqual(t, a.DensityAltitude().In(unit.DistanceFoot), 1725, 40, "density altitude")
}

func TestDensityAltitudeIsNegativeInDenseAir(t *testing.T) {
	a, _ := externalballistics.CreateAtmosphere(unit.MustCreateDistance(0, unit.DistanceFoot),
		unit.MustCreatePressure(31.0, unit.PressureInHg), unit.MustCreateTemperature(0, unit.TemperatureFahrenheit), 0)
	if a.DensityAltitude().In(unit.DistanceFoot) >= 0 {
		t.Errorf("dense air => negative density altitude, got %f", a.DensityAltitude().In(unit.DistanceFoot))
	}
}

func TestDensityAltitudeRisesWithHeatAndHumidity(t *testing.T) {
	altitude := unit.MustCreateDistance(5000, unit.DistanceFoot)
	standard := externalballistics.CreateICAOAtmosphere(altitude)
	hot, _ := externalballistics.CreateAtmosphere(altitude, standard.Pressure(), unit.MustCreateTemperature(90, unit.TemperatureFahrenheit), 0)
	hotAndHumid, _ := externalballistics.CreateAtmosphere(altitude, standard.Pressure(), unit.MustCreateTemperature(90, unit.TemperatureFahrenheit), 0.9)
	assertEqual(t, standard.DensityAltitude().In(unit.DistanceFoot), 5000, 0.01, "standard")
	if !(hot.DensityAltitude().In(unit.DistanceFoot) > standard.DensityAltitude().In(unit.DistanceFoot)) {
		t.Errorf("heat must raise the density altitude")
	}
	if !(hotAndHumid.DensityAltitude().In(unit.DistanceFoot) > hot.DensityAltitude().In(unit.DistanceFoot)) {
		t.Errorf("humidity must raise the density altitude")
	}
}
