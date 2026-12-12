package externalballistics_test

import (
	"bufio"
	"bytes"
	"math"
	"os"
	"strconv"
	"strings"
	"testing"

	externalballistics "github.com/gehtsoft-usa/go_ballisticcalc"
	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// standardTableReference is one "Report Trace" reference trajectory of an independent ballistics
// program (testdata/reference/ref_*.txt, copied verbatim from the .NET test resources).
type standardTableReference struct {
	bc, muzzleVelocityFps, weightGrain, sightHeightInch, zeroYards float64
	temperatureF, pressureInHg, humidityPercent, altitudeFeet      float64
	points                                                         []standardTableReferencePoint
}

type standardTableReferencePoint struct {
	rangeYd, velocityFps, pathInch float64
}

func parseStandardTableReference(t *testing.T, path string) standardTableReference {
	t.Helper()
	f, err := os.Open(path)
	if err != nil {
		t.Fatalf("open %s: %v", path, err)
	}
	defer f.Close()

	num := func(s string) float64 {
		v, err := strconv.ParseFloat(s, 64)
		if err != nil {
			t.Fatalf("%s: invalid number %q", path, s)
		}
		return v
	}

	var r standardTableReference
	scanner := bufio.NewScanner(f)
	for scanner.Scan() {
		var tokens []string
		for _, part := range strings.Split(scanner.Text(), "\t") {
			if p := strings.TrimSpace(part); p != "" {
				tokens = append(tokens, p)
			}
		}
		if len(tokens) == 0 {
			continue
		}
		// A data row starts with an integer range value:
		// Range Velocity Energy Path Drop Drift TOF CDFC Mntum ZeroAdj
		if _, err := strconv.Atoi(tokens[0]); err == nil {
			r.points = append(r.points, standardTableReferencePoint{num(tokens[0]), num(tokens[1]), num(tokens[3])})
			continue
		}
		for i := 0; i+1 < len(tokens); i++ {
			switch tokens[i] {
			case "Muzzle Vel:":
				r.muzzleVelocityFps = num(tokens[i+1])
			case "Bullet Wgt:":
				r.weightGrain = num(tokens[i+1])
			case "Sight Height:":
				r.sightHeightInch = num(tokens[i+1])
			case "Zeroed Rng:":
				r.zeroYards = num(tokens[i+1])
			case "Temperature:":
				r.temperatureF = num(tokens[i+1])
			case "Pressure:":
				r.pressureInHg = num(tokens[i+1])
			case "Humidity:":
				r.humidityPercent = num(tokens[i+1])
			case "Altitude:":
				r.altitudeFeet = num(tokens[i+1])
			default:
				if strings.HasSuffix(tokens[i], "BC:") {
					r.bc = num(tokens[i+1])
				}
			}
		}
	}
	return r
}

// TestStandardDragTableReference mirrors .NET StandardDragTableReferenceTest: the less-common standard
// drag tables (RA4, GI, G5, G6) against reference trajectories of an independent program, with the
// same tolerances (~2x the worst deviation observed in .NET).
func TestStandardDragTableReference(t *testing.T) {
	cases := []struct {
		name        string
		table       byte
		velocityPct float64
		dropMOA     float64
	}{
		{"ref_ra4", externalballistics.DragTableRA4, 0.30, 0.15},
		{"ref_gi", externalballistics.DragTableGI, 0.50, 0.30},
		{"ref_g5", externalballistics.DragTableG5, 0.20, 0.10},
		{"ref_g6", externalballistics.DragTableG6, 0.20, 0.10},
	}
	for _, c := range cases {
		c := c
		t.Run(c.name, func(t *testing.T) {
			runStandardTableReference(t, c.name, c.table, c.velocityPct, c.dropMOA)
		})
	}
}

func runStandardTableReference(t *testing.T, name string, table byte, velocityPct, dropMOA float64) {
	t.Helper()
	r := parseStandardTableReference(t, "testdata/reference/"+name+".txt")
	bc, err := externalballistics.CreateBallisticCoefficient(r.bc, table)
	if err != nil {
		t.Fatal(err)
	}
	ammo := externalballistics.CreateAmmunition(
		externalballistics.CreateProjectile(bc, unit.MustCreateWeight(r.weightGrain, unit.WeightGrain)),
		unit.MustCreateVelocity(r.muzzleVelocityFps, unit.VelocityFPS))
	weapon := externalballistics.CreateWeapon(unit.MustCreateDistance(r.sightHeightInch, unit.DistanceInch),
		externalballistics.CreateZeroInfo(unit.MustCreateDistance(r.zeroYards, unit.DistanceYard)))
	atmo, err := externalballistics.CreateAtmosphere(unit.MustCreateDistance(r.altitudeFeet, unit.DistanceFoot),
		unit.MustCreatePressure(r.pressureInHg, unit.PressureInHg),
		unit.MustCreateTemperature(r.temperatureF, unit.TemperatureFahrenheit), r.humidityPercent/100)
	if err != nil {
		t.Fatal(err)
	}
	calc := externalballistics.CreateTrajectoryCalculator()
	zero, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	shot := externalballistics.CreateShotParameters(zero.ZeroDropAdjustment(),
		unit.MustCreateDistance(r.points[len(r.points)-1].rangeYd, unit.DistanceYard),
		unit.MustCreateDistance(50, unit.DistanceYard))
	data, err := calc.Calculate(ammo, weapon, atmo, shot, nil)
	if err != nil {
		t.Fatal(err)
	}
	if len(data) != len(r.points) {
		t.Fatalf("point count: got %d want %d", len(data), len(r.points))
	}
	var worstVelPct, worstDropMOA float64
	for i, p := range data {
		e := r.points[i]
		assertEqual(t, p.TravelledDistance().In(unit.DistanceYard), e.rangeYd, 0.5, "distance")
		if e.velocityFps != 0 {
			worstVelPct = math.Max(worstVelPct, math.Abs(p.Velocity().In(unit.VelocityFPS)-e.velocityFps)/e.velocityFps*100)
		}
		if e.rangeYd >= 1 {
			errInch := math.Abs(p.Drop().In(unit.DistanceInch) - e.pathInch)
			worstDropMOA = math.Max(worstDropMOA, unit.MustCreateAngular(errInch/(e.rangeYd/100), unit.AngularInchesPer100Yd).In(unit.AngularMOA))
		}
	}
	t.Logf("%s: worst velocity %.3f%%, worst drop %.3f MOA over %d points", name, worstVelPct, worstDropMOA, len(data))
	if worstVelPct >= velocityPct {
		t.Errorf("worst velocity deviation %.3f%% >= %.2f%%", worstVelPct, velocityPct)
	}
	if worstDropMOA >= dropMOA {
		t.Errorf("worst drop deviation %.3f MOA >= %.2f MOA", worstDropMOA, dropMOA)
	}
}

// --- Warner Tool Company Doppler-radar reports (.NET WarnerReportTest) ---

type warnerDragRow struct{ mach, cd, bcG1, bcG7 float64 }

type warnerVelocityRow struct {
	distance unit.Distance
	velocity unit.Velocity
	time     float64
}

type warnerReport struct {
	name      string
	weight    unit.Weight
	diameter  unit.Distance
	baseTable byte
	drag      []warnerDragRow
	velocity  []warnerVelocityRow
}

func loadWarnerReport(t *testing.T, name string) warnerReport {
	t.Helper()
	f, err := os.Open("testdata/warner/" + name + ".txt")
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	num := func(s string) float64 {
		v, err := strconv.ParseFloat(s, 64)
		if err != nil {
			t.Fatalf("invalid number %q", s)
		}
		return v
	}
	distance := func(s string) unit.Distance {
		v, suffix := leadingNumber(s)
		switch suffix {
		case "yd":
			return unit.MustCreateDistance(v, unit.DistanceYard)
		case "in":
			return unit.MustCreateDistance(v, unit.DistanceInch)
		case "m":
			return unit.MustCreateDistance(v, unit.DistanceMeter)
		}
		t.Fatalf("unknown distance %q", s)
		return unit.Distance{}
	}
	velocity := func(s string) unit.Velocity {
		v, suffix := leadingNumber(s)
		switch suffix {
		case "ft/s":
			return unit.MustCreateVelocity(v, unit.VelocityFPS)
		case "m/s":
			return unit.MustCreateVelocity(v, unit.VelocityMPS)
		}
		t.Fatalf("unknown velocity %q", s)
		return unit.Velocity{}
	}

	var r warnerReport
	scanner := bufio.NewScanner(f)
	for scanner.Scan() {
		line := strings.TrimSpace(scanner.Text())
		if line == "" || line[0] == '#' {
			continue
		}
		fl := strings.Split(line, ";")
		switch fl[0] {
		case "bullet":
			r.name = fl[1]
			w, suffix := leadingNumber(fl[2])
			if suffix != "gr" {
				t.Fatalf("unknown weight %q", fl[2])
			}
			r.weight = unit.MustCreateWeight(w, unit.WeightGrain)
			r.diameter = distance(fl[3])
		case "base":
			r.baseTable = dragTableFromSuffix(t, fl[1])
		case "cd":
			r.drag = append(r.drag, warnerDragRow{num(fl[1]), num(fl[2]), num(fl[3]), num(fl[4])})
		case "v":
			r.velocity = append(r.velocity, warnerVelocityRow{distance(fl[1]), velocity(fl[2]), num(fl[3])})
		default:
			t.Fatalf("unexpected row %q", fl[0])
		}
	}
	return r
}

func (r warnerReport) bc(table byte, row warnerDragRow) float64 {
	if table == externalballistics.DragTableG1 {
		return row.bcG1
	}
	return row.bcG7
}

// multiBcTable synthesizes the report's multi-BC column (on the base curve specified) into a custom table
func (r warnerReport) multiBcTable(t *testing.T, table byte) externalballistics.DrgDragTable {
	t.Helper()
	knots := make([]externalballistics.BcAtMach, 0, len(r.drag))
	for _, row := range r.drag {
		knots = append(knots, externalballistics.CreateBcAtMach(row.mach, r.bc(table, row)))
	}
	drg, err := externalballistics.BuildDrgDragTable(r.name, r.weight, r.diameter, table, knots)
	if err != nil {
		t.Fatal(err)
	}
	return drg
}

func (r warnerReport) radarTable(t *testing.T) externalballistics.DrgDragTable {
	t.Helper()
	readings := make([]externalballistics.RadarReading, 0, len(r.velocity))
	for _, row := range r.velocity {
		readings = append(readings, externalballistics.CreateRadarReading(row.distance, row.velocity))
	}
	drg, err := externalballistics.CreateRadarDragTable(readings, r.weight, r.diameter, netDefaultAtmosphere(), r.name, unit.Distance{}, "")
	if err != nil {
		t.Fatal(err)
	}
	return drg
}

// warnerMeasuredAtmosphere is a representative atmosphere of the velocity tables: a warm day on a high
// desert range (6000 ft, 78 °F), ~0.77 of the standard air density.
func warnerMeasuredAtmosphere() externalballistics.Atmosphere {
	a, _ := externalballistics.CreateAtmosphere(unit.MustCreateDistance(6000, unit.DistanceFoot),
		unit.MustCreatePressure(23.98, unit.PressureInHg), unit.MustCreateTemperature(78, unit.TemperatureFahrenheit), 0.25)
	return a
}

func (r warnerReport) run(t *testing.T, table externalballistics.DrgDragTable, atmo externalballistics.Atmosphere) []externalballistics.TrajectoryData {
	t.Helper()
	projectile, err := table.CreateProjectile()
	if err != nil {
		t.Fatal(err)
	}
	ammo := externalballistics.CreateAmmunition(projectile, r.velocity[0].velocity)
	weapon := externalballistics.CreateWeapon(unit.MustCreateDistance(1.5, unit.DistanceInch),
		externalballistics.CreateZeroInfo(unit.MustCreateDistance(100, unit.DistanceYard)))
	calc := externalballistics.CreateTrajectoryCalculator()
	zero, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	data, err := calc.Calculate(ammo, weapon, atmo, externalballistics.CreateShotParameters(zero.ZeroDropAdjustment(),
		unit.MustCreateDistance(1500, unit.DistanceYard), unit.MustCreateDistance(100, unit.DistanceYard)), nil)
	if err != nil {
		t.Fatal(err)
	}
	return data
}

var warnerReports = []string{"warner_338_flatline", "warner_65_flatline"}

func TestWarnerRadarTableReproducesReportVelocityTable(t *testing.T) {
	for _, name := range warnerReports {
		r := loadWarnerReport(t, name)
		data := r.run(t, r.radarTable(t), netDefaultAtmosphere())
		for _, row := range r.velocity {
			p := pointAt(t, data, row.distance.In(unit.DistanceYard))
			expected := row.velocity.In(unit.VelocityFPS)
			assertEqual(t, p.Velocity().In(unit.VelocityFPS), expected, expected*0.0005, name+" velocity")
			assertEqual(t, p.Time().TotalSeconds(), row.time, 0.005, name+" time")
		}
	}
}

func TestWarnerMultiBcTableReproducesReportDragCoefficients(t *testing.T) {
	for _, name := range warnerReports {
		r := loadWarnerReport(t, name)
		table := r.multiBcTable(t, r.baseTable)
		fromG1 := r.multiBcTable(t, externalballistics.DragTableG1)
		fromG7 := r.multiBcTable(t, externalballistics.DragTableG7)
		for _, row := range r.drag {
			assertEqual(t, table.DragCoefficient(row.mach), row.cd, row.cd*0.005, name+" physical Cd")
			g7 := fromG7.DragCoefficient(row.mach)
			assertEqual(t, fromG1.DragCoefficient(row.mach), g7, g7*0.005, name+" independent of the base curve")
		}
	}
}

// The curve recovered from the velocity table is a constant ~0.78 of the curve synthesized from the
// CD/BC column: an air density ratio (the CD/BC columns are sea-level referenced, the velocities were
// measured at altitude).
func TestWarnerMultiBcAndRadarTablesDifferOnlyByAirDensity(t *testing.T) {
	for _, name := range warnerReports {
		r := loadWarnerReport(t, name)
		radar := r.radarTable(t)
		multiBc := r.multiBcTable(t, r.baseTable)
		var sum, lo, hi float64
		lo = math.Inf(1)
		points := radar.DataPoints()
		for _, p := range points {
			ratio := p.B / multiBc.DragCoefficient(p.A)
			sum += ratio
			lo, hi = math.Min(lo, ratio), math.Max(hi, ratio)
		}
		mean := sum / float64(len(points))
		if mean < 0.76 || mean > 0.80 {
			t.Errorf("%s: the mean ratio %.3f is not ~0.78", name, mean)
		}
		if (hi-lo)/mean >= 0.04 {
			t.Errorf("%s: the ratio must be Mach-independent, spread %.3f", name, (hi-lo)/mean)
		}
		const standardDensity = 1.2249959 // 0.076474 lb/ft³, the engine's drag normalization
		assertEqual(t, warnerMeasuredAtmosphere().Density()/standardDensity, mean, 0.02, name+" density factor")
	}
}

func TestWarnerMultiBcTrajectoryReproducesReportVelocities(t *testing.T) {
	for _, name := range warnerReports {
		r := loadWarnerReport(t, name)
		table := r.multiBcTable(t, r.baseTable)

		// the curve survives a .drg round trip and flies the same
		var buf bytes.Buffer
		if err := table.Write(&buf); err != nil {
			t.Fatal(err)
		}
		loaded, err := externalballistics.ReadDrgDragTable(&buf)
		if err != nil {
			t.Fatal(err)
		}

		radar := r.run(t, r.radarTable(t), netDefaultAtmosphere())
		for _, drg := range []externalballistics.DrgDragTable{table, loaded} {
			measured := r.run(t, drg, warnerMeasuredAtmosphere())
			for _, row := range r.velocity {
				expected := row.velocity.In(unit.VelocityFPS)
				got := pointAt(t, measured, row.distance.In(unit.DistanceYard)).Velocity().In(unit.VelocityFPS)
				assertEqual(t, got, expected, expected*0.005, name+" velocity at the measured density")
				// both paths of one report agree once each is given its own air density
				fromRadar := pointAt(t, radar, row.distance.In(unit.DistanceYard)).Velocity().In(unit.VelocityFPS)
				assertEqual(t, got, fromRadar, fromRadar*0.005, name+" both paths")
			}
		}

		// control: at sea level the sea-level-referenced curve is 10 %+ slow
		last := r.velocity[len(r.velocity)-1]
		seaLevel := pointAt(t, r.run(t, table, netDefaultAtmosphere()), last.distance.In(unit.DistanceYard)).Velocity().In(unit.VelocityFPS)
		if 1-seaLevel/last.velocity.In(unit.VelocityFPS) <= 0.10 {
			t.Errorf("%s: at sea level the curve must lose 10%%+ of the measured velocity", name)
		}
	}
}

// --- Exbal multi-BC report (.NET ExbalReportTest) ---

// dist (yd), drop (in) vs line of sight, wind (in, right negative), velocity (fps), energy (ft-lb), time (s)
var exbalReference = [][6]float64{
	{0.0, -1.5, 0.0, 2561.0, 2446.0, 0.0000},
	{100.0, 0.0, -0.8, 2368.0, 2091.0, 0.1218},
	{200.0, -4.7, -3.4, 2184.0, 1778.0, 0.2537},
	{300.0, -16.7, -8.0, 2003.0, 1497.0, 0.3970},
	{400.0, -37.4, -15.0, 1828.0, 1247.0, 0.5536},
	{500.0, -68.5, -24.6, 1663.0, 1031.0, 0.7256},
	{600.0, -112.2, -37.3, 1508.0, 848.0, 0.9150},
	{700.0, -171.3, -53.5, 1365.0, 695.0, 1.1242},
	{800.0, -249.0, -73.5, 1244.0, 577.0, 1.3546},
	{900.0, -349.2, -97.2, 1144.0, 488.0, 1.6065},
	{1000.0, -475.9, math.NaN(), 1069.0, 426.0, 1.8783},
}

func exbalAtmosphere() externalballistics.Atmosphere {
	a, _ := externalballistics.CreateAtmosphere(unit.MustCreateDistance(0, unit.DistanceFoot),
		unit.MustCreatePressure(29.53, unit.PressureInHg), unit.MustCreateTemperature(59, unit.TemperatureFahrenheit), 0.78)
	return a
}

// exbalRun zeros in calm air (Exbal's wind column is the drift left to correct, not part of the zero)
// and shoots in a 10 mph 3 o'clock wind. No rifling: the printout has no spin drift or jump.
func exbalRun(t *testing.T, projectile externalballistics.Projectile) []externalballistics.TrajectoryData {
	t.Helper()
	calc := externalballistics.CreateTrajectoryCalculator()
	ammo := externalballistics.CreateAmmunition(projectile, unit.MustCreateVelocity(2561, unit.VelocityFPS))
	weapon := externalballistics.CreateWeapon(unit.MustCreateDistance(1.5, unit.DistanceInch),
		externalballistics.CreateZeroInfo(unit.MustCreateDistance(100, unit.DistanceYard)))
	atmo := exbalAtmosphere()
	zero, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	wind := externalballistics.CreateOnlyWindInfo(unit.MustCreateVelocity(10, unit.VelocityMPH), unit.MustCreateAngular(90, unit.AngularDegree))
	data, err := calc.Calculate(ammo, weapon, atmo, externalballistics.CreateShotParameters(zero.ZeroDropAdjustment(),
		unit.MustCreateDistance(1000, unit.DistanceYard), unit.MustCreateDistance(100, unit.DistanceYard)), wind)
	if err != nil {
		t.Fatal(err)
	}
	return data
}

// Exbal's banded G1 BC (0.462 above 2600 fps, 0.447 down to 2100, 0.424 down to 1600, 0.405 below)
// rendered as near-step knots reproduces the whole printout within its own rounding.
func TestExbalBandedBcMatchesTheReport(t *testing.T) {
	soundFps := exbalAtmosphere().Mach().In(unit.VelocityFPS)
	const e = 0.001
	m2600, m2100, m1600 := 2600/soundFps, 2100/soundFps, 1600/soundFps
	knots := []externalballistics.BcAtMach{
		externalballistics.CreateBcAtMach(0.0, 0.405),
		externalballistics.CreateBcAtMach(m1600-e, 0.405), externalballistics.CreateBcAtMach(m1600+e, 0.424),
		externalballistics.CreateBcAtMach(m2100-e, 0.424), externalballistics.CreateBcAtMach(m2100+e, 0.447),
		externalballistics.CreateBcAtMach(m2600-e, 0.447), externalballistics.CreateBcAtMach(m2600+e, 0.462),
		externalballistics.CreateBcAtMach(5.0, 0.462),
	}
	table, err := externalballistics.BuildDrgDragTable("Sierra MatchKing .308 168gr HPBT", unit.MustCreateWeight(168, unit.WeightGrain),
		unit.MustCreateDistance(0.308, unit.DistanceInch), externalballistics.DragTableG1, knots)
	if err != nil {
		t.Fatal(err)
	}
	projectile, err := table.CreateProjectile()
	if err != nil {
		t.Fatal(err)
	}
	data := exbalRun(t, projectile)
	for _, r := range exbalReference {
		p := pointAt(t, data, r[0])
		assertEqual(t, p.Velocity().In(unit.VelocityFPS), r[3], 5, "velocity")
		assertEqual(t, p.Energy().In(unit.EnergyFootPound), r[4], 4, "energy")
		assertEqual(t, p.Drop().In(unit.DistanceInch), r[1], 0.5, "drop")
		assertEqual(t, p.Time().TotalSeconds(), r[5], 0.003, "time")
		if !math.IsNaN(r[2]) {
			assertEqual(t, -p.Windage().In(unit.DistanceInch), r[2], 0.3, "windage")
		}
	}
}

// Control: the single BC of the muzzle velocity band walks away from the report downrange.
func TestExbalSingleBcDriftsFromTheReport(t *testing.T) {
	bc, _ := externalballistics.CreateBallisticCoefficient(0.447, externalballistics.DragTableG1)
	data := exbalRun(t, externalballistics.CreateProjectile(bc, unit.MustCreateWeight(168, unit.WeightGrain)))
	assertEqual(t, pointAt(t, data, 200).Drop().In(unit.DistanceInch), -4.7, 0.5, "drop@200 yd")
	if pointAt(t, data, 1000).Velocity().In(unit.VelocityFPS) <= 1069+25 {
		t.Errorf("the single BC must be optimistic at 1000 yd (velocity)")
	}
	if pointAt(t, data, 1000).Drop().In(unit.DistanceInch) <= -475.9+8 {
		t.Errorf("the single BC must be optimistic at 1000 yd (drop)")
	}
}
