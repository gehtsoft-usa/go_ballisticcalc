package externalballistics_test

import (
	"bytes"
	"math"
	"testing"

	externalballistics "github.com/gehtsoft-usa/go_ballisticcalc"
	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// --- barrel twist (.NET BarrelTwistTest) ---

// 30 cal 220 gr ELD-X, 2600 fps
func eldxAmmo() externalballistics.Ammunition {
	bc, _ := externalballistics.CreateBallisticCoefficient(0.325, externalballistics.DragTableG7)
	return externalballistics.CreateAmmunition(externalballistics.CreateProjectileWithDimensions(bc,
		unit.MustCreateDistance(0.308, unit.DistanceInch), unit.MustCreateDistance(1.630, unit.DistanceInch),
		unit.MustCreateWeight(220, unit.WeightGrain)), unit.MustCreateVelocity(2600, unit.VelocityFPS))
}

func TestStabilityMatchesEngineMiller(t *testing.T) {
	sg, err := externalballistics.CalculateStability(eldxAmmo(), unit.MustCreateDistance(7, unit.DistanceInch), nil)
	if err != nil {
		t.Fatal(err)
	}
	assertEqual(t, sg, 2.78, 0.02, "Sg")
}

func TestRecommendedTwistIsInverseOfStability(t *testing.T) {
	ammo := eldxAmmo()
	twist, _ := externalballistics.RecommendedTwist(ammo, 2.78, nil)
	assertEqual(t, twist.In(unit.DistanceInch), 7.0, 0.05, "twist for Sg 2.78")

	hot, _ := externalballistics.CreateAtmosphere(unit.MustCreateDistance(0, unit.DistanceFoot),
		unit.MustCreatePressure(29.92, unit.PressureInHg), unit.MustCreateTemperature(100, unit.TemperatureFahrenheit), 0.5)
	for _, atmo := range []*externalballistics.Atmosphere{nil, &hot} {
		for _, sg := range []float64{1.2, 1.5, 2.0, 2.5} {
			twist, err := externalballistics.RecommendedTwist(ammo, sg, atmo)
			if err != nil {
				t.Fatal(err)
			}
			got, _ := externalballistics.CalculateStability(ammo, twist, atmo)
			assertEqual(t, got, sg, 1e-9, "round trip")
		}
	}
}

func TestRecommendedTwistMatchesPublishedMinimum(t *testing.T) {
	cases := []struct{ gr, dia, length, mv, published float64 }{
		{180, 0.284, 1.517, 2900, 9.0},  // Berger 7mm 180 VLD - published minimum 1:9"
		{185, 0.308, 1.495, 2650, 10.0}, // Berger .30 185 Juggernaut - published minimum 1:10"
	}
	for _, c := range cases {
		bc, _ := externalballistics.CreateBallisticCoefficient(0.3, externalballistics.DragTableG7)
		ammo := externalballistics.CreateAmmunition(externalballistics.CreateProjectileWithDimensions(bc,
			unit.MustCreateDistance(c.dia, unit.DistanceInch), unit.MustCreateDistance(c.length, unit.DistanceInch),
			unit.MustCreateWeight(c.gr, unit.WeightGrain)), unit.MustCreateVelocity(c.mv, unit.VelocityFPS))
		twist, _ := externalballistics.RecommendedTwist(ammo, 1.5, nil)
		assertEqual(t, twist.In(unit.DistanceInch), c.published, 0.4, "Sg 1.5 reproduces the published minimum twist")
	}
}

func TestRecommendTwistOrdersTwists(t *testing.T) {
	ammo := eldxAmmo()
	r, err := externalballistics.RecommendTwistDefault(ammo, nil)
	if err != nil {
		t.Fatal(err)
	}
	if r.MinimumStability() != 1.5 || r.OptimalStability() != 2.0 || r.MaximumStability() != 3.0 {
		t.Errorf("default targets")
	}
	if !(r.MinimumTwist().In(unit.DistanceInch) > r.OptimalTwist().In(unit.DistanceInch) &&
		r.OptimalTwist().In(unit.DistanceInch) > r.MaximumTwist().In(unit.DistanceInch)) {
		t.Errorf("a higher stability needs a faster (shorter) twist")
	}
	for _, c := range []struct {
		twist unit.Distance
		sg    float64
	}{{r.MinimumTwist(), 1.5}, {r.OptimalTwist(), 2.0}, {r.MaximumTwist(), 3.0}} {
		got, _ := externalballistics.CalculateStability(ammo, c.twist, nil)
		assertEqual(t, got, c.sg, 1e-9, "twist reaches its target")
	}
}

func TestBarrelTwistGuards(t *testing.T) {
	bc, _ := externalballistics.CreateBallisticCoefficient(0.325, externalballistics.DragTableG7)
	noDims := externalballistics.CreateAmmunition(externalballistics.CreateProjectile(bc,
		unit.MustCreateWeight(220, unit.WeightGrain)), unit.MustCreateVelocity(2600, unit.VelocityFPS))
	if _, err := externalballistics.CalculateStability(noDims, unit.MustCreateDistance(7, unit.DistanceInch), nil); err == nil {
		t.Error("the dimensions are required")
	}
	if _, err := externalballistics.RecommendedTwist(noDims, 1.5, nil); err == nil {
		t.Error("the dimensions are required")
	}
	if _, err := externalballistics.RecommendedTwist(eldxAmmo(), 0, nil); err == nil {
		t.Error("the target stability must be positive")
	}
	if _, err := externalballistics.RecommendTwist(eldxAmmo(), nil, 2.0, 1.5, 1.0); err == nil {
		t.Error("the targets must be ordered")
	}
}

// --- BC converter (.NET BallisticCoefficientConverterTest) ---

func TestConvertBallisticCoefficientRoundTrip(t *testing.T) {
	g7, _ := externalballistics.CreateBallisticCoefficient(0.325, externalballistics.DragTableG7)
	for _, mach := range []float64{1.2, 2.0, 3.0} {
		g1, err := externalballistics.ConvertBallisticCoefficient(g7, externalballistics.DragTableG1, mach)
		if err != nil {
			t.Fatal(err)
		}
		back, _ := externalballistics.ConvertBallisticCoefficient(g1, externalballistics.DragTableG7, mach)
		if g1.Table() != externalballistics.DragTableG1 || back.Table() != externalballistics.DragTableG7 {
			t.Errorf("tables")
		}
		assertEqual(t, back.Value(), g7.Value(), 1e-9, "round trip")
	}
}

func TestConvertG7ToG1MatchesPublishedPairs(t *testing.T) {
	atmo := netDefaultAtmosphere()
	g7, _ := externalballistics.CreateBallisticCoefficient(0.325, externalballistics.DragTableG7)
	eldx, _ := externalballistics.ConvertBallisticCoefficientAtVelocity(g7, externalballistics.DragTableG1, unit.MustCreateVelocity(2600, unit.VelocityFPS), atmo)
	if eldx.Value() < 0.55 || eldx.Value() > 0.75 {
		t.Errorf("ELD-X G1 %.3f out of the ballpark of the published 0.650", eldx.Value())
	}
	pairs := []struct{ g7, g1 float64 }{
		{0.325, 0.650}, {0.351, 0.697}, {0.278, 0.552}, {0.315, 0.625}, {0.381, 0.743}, {0.253, 0.505},
	}
	for _, p := range pairs {
		src, _ := externalballistics.CreateBallisticCoefficient(p.g7, externalballistics.DragTableG7)
		g1, err := externalballistics.ConvertBallisticCoefficientAtVelocity(src, externalballistics.DragTableG1, unit.MustCreateVelocity(2500, unit.VelocityFPS), atmo)
		if err != nil {
			t.Fatal(err)
		}
		assertEqual(t, g1.Value(), p.g1, p.g1*0.025, "published G1")
	}
}

func TestConvertBallisticCoefficientIsVelocityDependent(t *testing.T) {
	g7, _ := externalballistics.CreateBallisticCoefficient(0.325, externalballistics.DragTableG7)
	slow, _ := externalballistics.ConvertBallisticCoefficient(g7, externalballistics.DragTableG1, 1.2)
	fast, _ := externalballistics.ConvertBallisticCoefficient(g7, externalballistics.DragTableG1, 3.0)
	if math.Abs(slow.Value()-fast.Value()) <= 0.02 {
		t.Errorf("the G1/G7 ratio varies with Mach")
	}
	same, _ := externalballistics.ConvertBallisticCoefficient(g7, externalballistics.DragTableG7, 2.0)
	if same.Value() != g7.Value() || same.Table() != g7.Table() {
		t.Errorf("the same table returns the input")
	}
}

func TestConvertBallisticCoefficientGuards(t *testing.T) {
	g7, _ := externalballistics.CreateBallisticCoefficient(0.325, externalballistics.DragTableG7)
	table := buildFlat(t, externalballistics.DragTableG7, 0.3)
	ff, _ := table.BallisticCoefficient(1, externalballistics.FF)
	gc, _ := table.BallisticCoefficient(1, externalballistics.BC)
	if _, err := externalballistics.ConvertBallisticCoefficient(ff, externalballistics.DragTableG1, 2.0); err == nil {
		t.Error("a form factor cannot be converted")
	}
	if _, err := externalballistics.ConvertBallisticCoefficient(gc, externalballistics.DragTableG1, 2.0); err == nil {
		t.Error("GC cannot be converted")
	}
	if _, err := externalballistics.ConvertBallisticCoefficient(g7, externalballistics.DragTableGC, 2.0); err == nil {
		t.Error("cannot convert to GC")
	}
	if _, err := externalballistics.ConvertBallisticCoefficient(g7, externalballistics.DragTableG1, 0); err == nil {
		t.Error("the Mach must be positive")
	}
	if _, err := externalballistics.ConvertBallisticCoefficientAtVelocity(g7, externalballistics.DragTableG1, unit.MustCreateVelocity(0, unit.VelocityFPS), netDefaultAtmosphere()); err == nil {
		t.Error("the velocity must be positive")
	}
}

// --- moving target lead (.NET MovingTargetLeadTest) ---

func mph(v float64) unit.Velocity                   { return unit.MustCreateVelocity(v, unit.VelocityMPH) }
func degrees(a float64) unit.Angular                { return unit.MustCreateAngular(a, unit.AngularDegree) }
func seconds(s float64) externalballistics.Timespan { return externalballistics.CreateTimespan(s) }

func TestMovingTargetLead(t *testing.T) {
	full := externalballistics.MovingTargetLead(mph(10), degrees(90), seconds(1.5))
	assertEqual(t, full.In(unit.DistanceMeter), mph(10).In(unit.VelocityMPS)*1.5, 1e-9, "full crossing")

	for _, dir := range []float64{0, 180} {
		assertEqual(t, externalballistics.MovingTargetLead(mph(15), degrees(dir), seconds(1)).In(unit.DistanceMeter), 0, 1e-9, "no crossing")
	}

	fromRight := externalballistics.MovingTargetLead(mph(12), degrees(90), seconds(1)).In(unit.DistanceMeter)
	fromLeft := externalballistics.MovingTargetLead(mph(12), degrees(270), seconds(1)).In(unit.DistanceMeter)
	if fromRight <= 0 {
		t.Errorf("a target crossing from the right leads left (+)")
	}
	assertEqual(t, fromLeft, -fromRight, 1e-9, "opposite crossings")

	partial := externalballistics.MovingTargetLead(mph(10), degrees(30), seconds(2)).In(unit.DistanceMeter)
	full2 := externalballistics.MovingTargetLead(mph(10), degrees(90), seconds(2)).In(unit.DistanceMeter)
	assertEqual(t, partial, full2*math.Sin(math.Pi/6), 1e-9, "partial crossing")

	rangeTo := unit.MustCreateDistance(300, unit.DistanceYard)
	lead := externalballistics.MovingTargetLead(mph(10), degrees(90), seconds(0.6)).In(unit.DistanceMeter)
	angle := externalballistics.MovingTargetLeadAngle(mph(10), degrees(90), seconds(0.6), rangeTo)
	assertEqual(t, angle.In(unit.AngularRadian), math.Atan(lead/rangeTo.In(unit.DistanceMeter)), 1e-9, "lead angle")
}

func TestMovingTargetLeadAtPoint(t *testing.T) {
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo, weapon, atmo := zeroTestAmmo(), zeroTestRifle(100, false), netDefaultAtmosphere()
	zero, _ := calc.CalculateZeroParameters(ammo, weapon, atmo)
	data := calc.Trajectory(ammo, weapon, atmo, externalballistics.CreateShotParameters(zero.ZeroDropAdjustment(),
		unit.MustCreateDistance(500, unit.DistanceYard), unit.MustCreateDistance(100, unit.DistanceYard)), nil)
	point := pointAt(t, data, 300)
	if externalballistics.MovingTargetLeadAtPoint(mph(8), degrees(90), point).In(unit.DistanceMeter) !=
		externalballistics.MovingTargetLead(mph(8), degrees(90), point.Time()).In(unit.DistanceMeter) {
		t.Errorf("the point overload uses the point's time of flight")
	}
	if externalballistics.MovingTargetLeadAngleAtPoint(mph(8), degrees(90), point).In(unit.AngularMil) !=
		externalballistics.MovingTargetLeadAngle(mph(8), degrees(90), point.Time(), point.TravelledDistance()).In(unit.AngularMil) {
		t.Errorf("the point overload uses the point's time of flight and distance")
	}
}

// --- point-blank range (.NET PointBlankRangeTest) ---

const pbrStepYd = 5

// pbrTrajectory is a 168 gr G7 trajectory zeroed at 250 yd, calculated with a 5 yd step
func pbrTrajectory(t *testing.T, maxYd float64) []externalballistics.TrajectoryData {
	t.Helper()
	calc := externalballistics.CreateTrajectoryCalculator()
	bc, _ := externalballistics.CreateBallisticCoefficient(0.223, externalballistics.DragTableG7)
	ammo := externalballistics.CreateAmmunition(externalballistics.CreateProjectile(bc, unit.MustCreateWeight(168, unit.WeightGrain)),
		unit.MustCreateVelocity(2700, unit.VelocityFPS))
	weapon := externalballistics.CreateWeapon(unit.MustCreateDistance(1.5, unit.DistanceInch),
		externalballistics.CreateZeroInfo(unit.MustCreateDistance(250, unit.DistanceYard)))
	atmo := netDefaultAtmosphere()
	zero, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	return calc.Trajectory(ammo, weapon, atmo, externalballistics.CreateShotParameters(zero.ZeroDropAdjustment(),
		unit.MustCreateDistance(maxYd, unit.DistanceYard), unit.MustCreateDistance(pbrStepYd, unit.DistanceYard)), nil)
}

func dropInchAt(t *testing.T, data []externalballistics.TrajectoryData, at unit.Distance) float64 {
	t.Helper()
	return pointAt(t, data, at.In(unit.DistanceYard)).Drop().In(unit.DistanceInch)
}

func inches(x float64) unit.Distance { return unit.MustCreateDistance(x, unit.DistanceInch) }

func TestPointBlankRangeCenterAim(t *testing.T) {
	data := pbrTrajectory(t, 700)
	r, err := externalballistics.AnalyzePointBlankRange(data, inches(10), externalballistics.PointBlankAimCenter)
	if err != nil {
		t.Fatal(err)
	}
	for _, at := range []unit.Distance{r.MinimumRange(), r.MaximumRange()} {
		if d := dropInchAt(t, data, at); d < -5 || d > 5 {
			t.Errorf("the corridor edge at %v is outside +-5 in: %f", at, d)
		}
	}
	past := unit.MustCreateDistance(r.MaximumRange().In(unit.DistanceYard)+pbrStepYd, unit.DistanceYard)
	if dropInchAt(t, data, past) >= -5 {
		t.Errorf("one step past the far edge the path must have dropped below the zone")
	}
	if !(r.MaximumRange().In(unit.DistanceYard) > r.MinimumRange().In(unit.DistanceYard)) {
		t.Errorf("maximum range must be past the minimum range")
	}
	if o := r.MaximumOrdinateRange().In(unit.DistanceYard); o < r.MinimumRange().In(unit.DistanceYard) || o > r.MaximumRange().In(unit.DistanceYard) {
		t.Errorf("the maximum ordinate lies inside the corridor")
	}
	assertEqual(t, r.DangerSpace().In(unit.DistanceYard), r.MaximumRange().In(unit.DistanceYard)-r.MinimumRange().In(unit.DistanceYard), 1e-6, "danger space")
	if !r.HasNearZero() || !r.HasFarZero() {
		t.Errorf("a 250 yd zero crosses the line of sight twice")
	}
}

func TestPointBlankRangeBottomAim(t *testing.T) {
	data := pbrTrajectory(t, 700)
	bottom, err := externalballistics.AnalyzePointBlankRange(data, inches(10), externalballistics.PointBlankAimBottom)
	if err != nil {
		t.Fatal(err)
	}
	for _, at := range []unit.Distance{bottom.MinimumRange(), bottom.MaximumRange()} {
		if d := dropInchAt(t, data, at); d < 0 || d > 10 {
			t.Errorf("the corridor edge at %v is outside 0..10 in: %f", at, d)
		}
	}
	past := unit.MustCreateDistance(bottom.MaximumRange().In(unit.DistanceYard)+pbrStepYd, unit.DistanceYard)
	if dropInchAt(t, data, past) >= 0 {
		t.Errorf("one step past the far edge the path must be below the line of sight")
	}
	center, _ := externalballistics.AnalyzePointBlankRange(data, inches(10), externalballistics.PointBlankAimCenter)
	if !(center.MaximumRange().In(unit.DistanceYard) > bottom.MaximumRange().In(unit.DistanceYard)) ||
		!(center.MinimumRange().In(unit.DistanceYard) < bottom.MinimumRange().In(unit.DistanceYard)) {
		t.Errorf("the center hold reaches farther and starts earlier")
	}
}

func TestPointBlankRangeProperties(t *testing.T) {
	data := pbrTrajectory(t, 700)
	r, _ := externalballistics.AnalyzePointBlankRange(data, inches(10), externalballistics.PointBlankAimCenter)
	peak := math.Inf(-1)
	for _, p := range data {
		peak = math.Max(peak, p.Drop().In(unit.DistanceInch))
	}
	assertEqual(t, r.MaximumOrdinate().In(unit.DistanceInch), peak, 1e-6, "maximum ordinate")
	assertEqual(t, dropInchAt(t, data, r.MaximumOrdinateRange()), peak, 1e-6, "maximum ordinate range")

	small, _ := externalballistics.AnalyzePointBlankRange(data, inches(6), externalballistics.PointBlankAimCenter)
	large, _ := externalballistics.AnalyzePointBlankRange(data, inches(12), externalballistics.PointBlankAimCenter)
	if large.MaximumRange().In(unit.DistanceYard) < small.MaximumRange().In(unit.DistanceYard) {
		t.Errorf("a larger vital zone reaches no less far")
	}

	if _, err := externalballistics.AnalyzePointBlankRange(data, inches(0), externalballistics.PointBlankAimCenter); err == nil {
		t.Error("the vital zone must be positive")
	}
	if _, err := externalballistics.AnalyzePointBlankRange(nil, inches(10), externalballistics.PointBlankAimCenter); err == nil {
		t.Error("an empty trajectory must be rejected")
	}
	short := pbrTrajectory(t, 200)
	if _, err := externalballistics.AnalyzePointBlankRange(short, inches(400), externalballistics.PointBlankAimCenter); err == nil {
		t.Error("a trajectory that never leaves the corridor must be rejected")
	}
}

// --- radar drag table (.NET RadarDragTableFactoryTest) ---

const radarWeightGr, radarDiameterIn, radarRefBc = 168.0, 0.308, 0.223

// radarReference samples a 168 gr G7 trajectory to 600 yd as radar readings
func radarReference(t *testing.T, stepYd float64) ([]externalballistics.TrajectoryData, []externalballistics.RadarReading) {
	t.Helper()
	calc := externalballistics.CreateTrajectoryCalculator()
	bc, _ := externalballistics.CreateBallisticCoefficient(radarRefBc, externalballistics.DragTableG7)
	ammo := externalballistics.CreateAmmunition(externalballistics.CreateProjectile(bc, unit.MustCreateWeight(radarWeightGr, unit.WeightGrain)),
		unit.MustCreateVelocity(2700, unit.VelocityFPS))
	weapon := externalballistics.CreateWeapon(unit.MustCreateDistance(1.5, unit.DistanceInch),
		externalballistics.CreateZeroInfo(unit.MustCreateDistance(100, unit.DistanceYard)))
	atmo := netDefaultAtmosphere()
	zero, _ := calc.CalculateZeroParameters(ammo, weapon, atmo)
	data := calc.Trajectory(ammo, weapon, atmo, externalballistics.CreateShotParameters(zero.ZeroDropAdjustment(),
		unit.MustCreateDistance(600, unit.DistanceYard), unit.MustCreateDistance(stepYd, unit.DistanceYard)), nil)
	readings := make([]externalballistics.RadarReading, 0, len(data))
	for _, p := range data {
		readings = append(readings, externalballistics.CreateRadarReading(p.TravelledDistance(), p.Velocity()))
	}
	return data, readings
}

func radarTable(t *testing.T, readings []externalballistics.RadarReading) externalballistics.DrgDragTable {
	t.Helper()
	table, err := externalballistics.CreateRadarDragTable(readings, unit.MustCreateWeight(radarWeightGr, unit.WeightGrain),
		inches(radarDiameterIn), netDefaultAtmosphere(), "", unit.Distance{}, "")
	if err != nil {
		t.Fatal(err)
	}
	return table
}

func TestRadarDragTableReproducesReferenceVelocity(t *testing.T) {
	reference, readings := radarReference(t, 10)
	table := radarTable(t, readings)
	projectile, err := table.CreateProjectile()
	if err != nil {
		t.Fatal(err)
	}
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo := externalballistics.CreateAmmunition(projectile, unit.MustCreateVelocity(2700, unit.VelocityFPS))
	weapon := externalballistics.CreateWeapon(unit.MustCreateDistance(1.5, unit.DistanceInch),
		externalballistics.CreateZeroInfo(unit.MustCreateDistance(100, unit.DistanceYard)))
	atmo := netDefaultAtmosphere()
	zero, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	rebuilt := calc.Trajectory(ammo, weapon, atmo, externalballistics.CreateShotParameters(zero.ZeroDropAdjustment(),
		unit.MustCreateDistance(600, unit.DistanceYard), unit.MustCreateDistance(50, unit.DistanceYard)), nil)
	for _, p := range rebuilt {
		ref := pointAt(t, reference, p.TravelledDistance().In(unit.DistanceYard)).Velocity().In(unit.VelocityFPS)
		assertEqual(t, p.Velocity().In(unit.VelocityFPS), ref, ref*0.01, "velocity")
	}
}

func TestRadarDragTableRecoversPhysicalDragCoefficient(t *testing.T) {
	_, readings := radarReference(t, 5)
	table := radarTable(t, readings)
	formFactor := radarWeightGr / 7000.0 / (radarDiameterIn * radarDiameterIn) / radarRefBc
	g7 := buildFlat(t, externalballistics.DragTableG7, drgSampleSd) // Cd_base on the G7 grid
	for _, mach := range []float64{1.8, 2.0, 2.2} {
		expected := g7.DragCoefficient(mach) * formFactor
		assertEqual(t, table.DragCoefficient(mach), expected, expected*0.05, "physical Cd")
	}
}

func TestRadarDragTableMetadata(t *testing.T) {
	_, readings := radarReference(t, 10)
	table := radarTable(t, readings)
	assertEqual(t, table.Weight().In(unit.WeightGrain), radarWeightGr, 1e-6, "weight")
	assertEqual(t, table.Diameter().In(unit.DistanceInch), radarDiameterIn, 1e-6, "diameter")
	if table.HasBulletLength() || table.Source() != "radar data" || table.Name() != "radar" {
		t.Errorf("defaults: length %v source %q name %q", table.HasBulletLength(), table.Source(), table.Name())
	}

	named, err := externalballistics.CreateRadarDragTable(readings, unit.MustCreateWeight(radarWeightGr, unit.WeightGrain),
		inches(radarDiameterIn), netDefaultAtmosphere(), "168 SMK", inches(1.226), "LabRadar 2026-07-26")
	if err != nil {
		t.Fatal(err)
	}
	var buf bytes.Buffer
	if err := named.Write(&buf); err != nil {
		t.Fatal(err)
	}
	reopened, err := externalballistics.ReadDrgDragTable(&buf)
	if err != nil {
		t.Fatal(err)
	}
	if reopened.Name() != "168 SMK" || reopened.Source() != "LabRadar 2026-07-26" {
		t.Errorf("metadata after a round trip: %q %q", reopened.Name(), reopened.Source())
	}
	assertEqual(t, reopened.BulletLength().In(unit.DistanceInch), 1.226, 1e-6, "length after a round trip")
}

func TestRadarDragTableGuards(t *testing.T) {
	reading := func(yd, fps float64) externalballistics.RadarReading {
		return externalballistics.CreateRadarReading(unit.MustCreateDistance(yd, unit.DistanceYard), unit.MustCreateVelocity(fps, unit.VelocityFPS))
	}
	create := func(readings []externalballistics.RadarReading, weightGr float64) error {
		_, err := externalballistics.CreateRadarDragTable(readings, unit.MustCreateWeight(weightGr, unit.WeightGrain),
			inches(radarDiameterIn), netDefaultAtmosphere(), "", unit.Distance{}, "")
		return err
	}
	if create(nil, radarWeightGr) == nil {
		t.Error("no readings must be rejected")
	}
	if create([]externalballistics.RadarReading{reading(0, 2700), reading(100, 2500)}, radarWeightGr) == nil {
		t.Error("too few readings must be rejected")
	}
	if create([]externalballistics.RadarReading{reading(0, 2700), reading(100, 2500), reading(200, 2550)}, radarWeightGr) == nil {
		t.Error("a rising velocity must be rejected")
	}
	_, readings := radarReference(t, 10)
	if create(readings, 0) == nil {
		t.Error("a non-positive weight must be rejected")
	}
}
