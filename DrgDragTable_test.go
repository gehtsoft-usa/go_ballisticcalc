package externalballistics_test

import (
	"bytes"
	"io/ioutil"
	"math"
	"os"
	"path/filepath"
	"strings"
	"testing"

	externalballistics "github.com/gehtsoft-usa/go_ballisticcalc"
	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// the sample bullet of the .NET DrgDragTableFactoryTest: 168 gr, .308, 1.215 in
var drgSampleWeight = unit.MustCreateWeight(168, unit.WeightGrain)
var drgSampleDiameter = unit.MustCreateDistance(0.308, unit.DistanceInch)
var drgSampleLength = unit.MustCreateDistance(1.215, unit.DistanceInch)

// drgSampleSd is the sectional density of the sample bullet - the scale the synthesized curve is on
const drgSampleSd = 168 / 7000.0 / (0.308 * 0.308)

func buildSample(t *testing.T, base byte, knots []externalballistics.BcAtMach) externalballistics.DrgDragTable {
	t.Helper()
	table, err := externalballistics.BuildDrgDragTable("sample", drgSampleWeight, drgSampleDiameter, base, knots)
	if err != nil {
		t.Fatalf("BuildDrgDragTable: %v", err)
	}
	return table.WithBulletLength(drgSampleLength).WithSource("unit-test")
}

// buildFlat builds a custom drag table from a base table with a single flat BC knot of value k.
func buildFlat(t *testing.T, base byte, k float64) externalballistics.DrgDragTable {
	t.Helper()
	return buildSample(t, base, []externalballistics.BcAtMach{externalballistics.CreateBcAtMach(0, k)})
}

// TestDrgFlatBcScalesBaseCurve checks Cd(M) = Cd_base(M) / BC(M) * SD on the base curve's own Mach grid.
func TestDrgFlatBcScalesBaseCurve(t *testing.T) {
	base := buildFlat(t, externalballistics.DragTableG1, 1.0)
	scaled := buildFlat(t, externalballistics.DragTableG1, 0.5)

	bp := base.DataPoints()
	sp := scaled.DataPoints()
	if len(bp) != len(sp) {
		t.Fatalf("point count mismatch: base %d scaled %d", len(bp), len(sp))
	}
	for i := range bp {
		if bp[i].A != sp[i].A {
			t.Errorf("point %d mach mismatch: base %.4f scaled %.4f", i, bp[i].A, sp[i].A)
		}
		if math.Abs(sp[i].B*0.5-bp[i].B) > 1e-12 {
			t.Errorf("point %d: scaled*0.5=%.8f base=%.8f", i, sp[i].B*0.5, bp[i].B)
		}
	}

	// Spot-check that flat-1.0 reproduces the known G1 base coefficients times the sectional density.
	known := map[float64]float64{0.00: 0.2629, 0.50: 0.2032, 1.00: 0.4805}
	for _, p := range bp {
		if want, ok := known[p.A]; ok {
			if math.Abs(p.B-want*drgSampleSd) > 1e-12 {
				t.Errorf("G1 base at mach %.2f: got %.6f want %.6f", p.A, p.B, want*drgSampleSd)
			}
		}
	}

	// the form factor of one the table is run with resolves to the sectional density it was scaled by
	projectile, err := base.CreateProjectile()
	if err != nil {
		t.Fatal(err)
	}
	if projectile.BallisticCoefficient().ValueType() != externalballistics.FF || projectile.BallisticCoefficient().Value() != 1 ||
		projectile.BallisticCoefficient().Table() != externalballistics.DragTableGC {
		t.Errorf("the projectile must carry a GC form factor of one")
	}
	assertEqual(t, projectile.GetBallisticCoefficient(), drgSampleSd, 1e-12, "effective BC")
	if !projectile.HasDimensions() {
		t.Errorf("the bullet length makes the projectile dimensioned")
	}
}

// TestDrgBcInterpolation checks the piecewise-linear BC(M) with flat extrapolation, by comparing a
// two-knot table against a flat-1.0 (base) table: Cd(M) == Cd_base(M) * SD / BC(M).
func TestDrgBcInterpolation(t *testing.T) {
	base := buildFlat(t, externalballistics.DragTableG1, 1.0)
	table := buildSample(t, externalballistics.DragTableG1, []externalballistics.BcAtMach{
		externalballistics.CreateBcAtMach(1.0, 0.2),
		externalballistics.CreateBcAtMach(2.0, 0.4),
	})

	expectedBc := func(m float64) float64 {
		switch {
		case m <= 1.0:
			return 0.2
		case m >= 2.0:
			return 0.4
		default:
			return 0.2 + (m-1.0)*0.2
		}
	}

	bp := base.DataPoints()
	tp := table.DataPoints()
	for i := range tp {
		want := bp[i].B / expectedBc(tp[i].A)
		if math.Abs(tp[i].B-want) > 1e-12 {
			t.Errorf("mach %.3f: Cd got %.8f want %.8f", tp[i].A, tp[i].B, want)
		}
	}
}

func drgTrajectory(t *testing.T, projectile externalballistics.Projectile) []externalballistics.TrajectoryData {
	t.Helper()
	ammo := externalballistics.CreateAmmunition(projectile, unit.MustCreateVelocity(2700, unit.VelocityFPS))
	zero := externalballistics.CreateZeroInfo(unit.MustCreateDistance(100, unit.DistanceYard))
	weapon := externalballistics.CreateWeapon(unit.MustCreateDistance(1.5, unit.DistanceInch), zero)
	atmo := netDefaultAtmosphere()
	calc := externalballistics.CreateTrajectoryCalculator()
	z, err := calc.CalculateZeroParameters(ammo, weapon, atmo)
	if err != nil {
		t.Fatal(err)
	}
	shot := externalballistics.CreateShotParameters(unit.MustCreateAngular(0, unit.AngularRadian),
		unit.MustCreateDistance(1000, unit.DistanceYard),
		unit.MustCreateDistance(100, unit.DistanceYard)).Apply(z)
	data, err := calc.Calculate(ammo, weapon, atmo, shot, nil)
	if err != nil {
		t.Fatal(err)
	}
	return data
}

// TestDrgFlatBcReproducesStandardTrajectory is the identity check: a flat-BC custom (GC) table run
// with its form factor of one reproduces the standard-table trajectory run with that BC. Mirrors the
// .NET DrgDragTableFactoryTest.FlatBc_ReproducesStandardTrajectory.
func TestDrgFlatBcReproducesStandardTrajectory(t *testing.T) {
	const k = 0.475
	stdBc, err := externalballistics.CreateBallisticCoefficient(k, externalballistics.DragTableG7)
	if err != nil {
		t.Fatalf("CreateBallisticCoefficient: %v", err)
	}
	gcProjectile, err := buildFlat(t, externalballistics.DragTableG7, k).CreateProjectile()
	if err != nil {
		t.Fatal(err)
	}

	std := drgTrajectory(t, externalballistics.CreateProjectile(stdBc, drgSampleWeight))
	gc := drgTrajectory(t, gcProjectile)
	if len(std) != len(gc) {
		t.Fatalf("length mismatch: std %d gc %d", len(std), len(gc))
	}
	for i := range std {
		dv := math.Abs(std[i].Velocity().In(unit.VelocityFPS) - gc[i].Velocity().In(unit.VelocityFPS))
		dd := math.Abs(std[i].Drop().In(unit.DistanceInch) - gc[i].Drop().In(unit.DistanceInch))
		if dv > 0.05 {
			t.Errorf("point %d velocity delta %.4f fps > 0.05", i, dv)
		}
		if dd > 0.02 {
			t.Errorf("point %d drop delta %.4f in > 0.02", i, dd)
		}
	}
}

func TestDrgBuildGuards(t *testing.T) {
	okKnots := []externalballistics.BcAtMach{externalballistics.CreateBcAtMach(0, 0.5)}
	build := func(w unit.Weight, d unit.Distance, base byte, knots []externalballistics.BcAtMach) error {
		_, err := externalballistics.BuildDrgDragTable("x", w, d, base, knots)
		return err
	}

	if build(drgSampleWeight, drgSampleDiameter, externalballistics.DragTableGC, okKnots) == nil {
		t.Error("expected error for GC base table")
	}
	if build(drgSampleWeight, drgSampleDiameter, externalballistics.DragTableG1, nil) == nil {
		t.Error("expected error for empty knots")
	}
	badKnots := []externalballistics.BcAtMach{externalballistics.CreateBcAtMach(1.0, 0)}
	if build(drgSampleWeight, drgSampleDiameter, externalballistics.DragTableG1, badKnots) == nil {
		t.Error("expected error for non-positive BC")
	}
	// the weight and the diameter set the scale of the curve, so they are required
	if build(drgSampleWeight, unit.Distance{}, externalballistics.DragTableG1, okKnots) == nil {
		t.Error("expected error for a missing diameter")
	}
	if build(unit.Weight{}, drgSampleDiameter, externalballistics.DragTableG1, okKnots) == nil {
		t.Error("expected error for a missing weight")
	}
	// CreateBallisticCoefficient must reject GC (previously panicked).
	if _, err := externalballistics.CreateBallisticCoefficient(1.0, externalballistics.DragTableGC); err == nil {
		t.Error("expected error creating a standard BC with the GC table")
	}
}

// TestDrgOpenFile reads a real .drg (BRL) file and checks the points and metadata.
func TestDrgOpenFile(t *testing.T) {
	table, err := externalballistics.OpenDrgDragTable("testdata/drg/sierra_168_brl.drg")
	if err != nil {
		t.Fatalf("OpenDrgDragTable: %v", err)
	}
	points := table.DataPoints()
	if len(points) < 2 {
		t.Fatalf("expected multiple points, got %d", len(points))
	}
	for i := 1; i < len(points); i++ {
		if points[i].A < points[i-1].A {
			t.Errorf("points not sorted at %d: %.3f < %.3f", i, points[i].A, points[i-1].A)
		}
	}
	if !table.HasMetadata() {
		t.Fatal("expected metadata from the BRL header")
	}
	// weightKg 0.01089 ~= 168 gr; diameterM 0.00782 ~= 0.308 in
	if got := table.Weight().In(unit.WeightGrain); math.Abs(got-168) > 1 {
		t.Errorf("weight: got %.2f gr want ~168", got)
	}
	if got := table.Diameter().In(unit.DistanceInch); math.Abs(got-0.308) > 0.002 {
		t.Errorf("diameter: got %.4f in want ~0.308", got)
	}
	// the 5th and the 6th header fields: length in meters and the data source
	if !table.HasBulletLength() {
		t.Fatal("expected the bullet length from the header")
	}
	assertEqual(t, table.BulletLength().In(unit.DistanceMeter), 0.03114, 1e-9, "bullet length")
	if table.Source() != "Radar Data" {
		t.Errorf("source: got %q", table.Source())
	}
}

func readDrgText(t *testing.T, text string) (externalballistics.DrgDragTable, error) {
	t.Helper()
	return externalballistics.ReadDrgDragTable(strings.NewReader(text))
}

func TestDrgHeaderGuards(t *testing.T) {
	if _, err := readDrgText(t, "CFM,name,0.01\n0.3 1.0\n0.3 2.0\n"); err == nil {
		t.Error("a header with too few fields must be rejected")
	}
	if _, err := readDrgText(t, "XYZ,name,0.01,0.007,0,0\n0.3 1.0\n0.3 2.0\n"); err == nil {
		t.Error("an unknown tag must be rejected")
	}
	if _, err := readDrgText(t, "CFM,name,0.01,0.007,0,0\n"); err == nil {
		t.Error("a header without points must be rejected")
	}

	// the bullet length and the source are optional (or zeroed, as older files have them)
	table, err := readDrgText(t, "CFM, no-metadata, 0.01089, 0.00782,0,\n0.14 0\n0.30 1\n0.25 5\n")
	if err != nil {
		t.Fatal(err)
	}
	if table.Name() != "no-metadata" || table.HasBulletLength() || table.Source() != "drg file" {
		t.Errorf("optional fields: name %q length %v source %q", table.Name(), table.HasBulletLength(), table.Source())
	}
}

// The format has two header tags in the wild, CFM and BRL, and they mean the same table.
func TestDrgCfmAndBrlHeadersReadIdentically(t *testing.T) {
	const body = "0.14 0\n0.43 1\n0.35 2\n0.32 2.5\n"
	const header = " a bullet, 0.01089, 0.00782, 0.03114, Radar Data"
	cfm, err := readDrgText(t, "CFM,"+header+"\n"+body)
	if err != nil {
		t.Fatal(err)
	}
	brl, err := readDrgText(t, "BRL,"+header+"\n"+body)
	if err != nil {
		t.Fatal(err)
	}
	cp, bp := cfm.DataPoints(), brl.DataPoints()
	if len(cp) != len(bp) {
		t.Fatalf("point count %d vs %d", len(cp), len(bp))
	}
	for i := range cp {
		if cp[i] != bp[i] {
			t.Errorf("point %d differs", i)
		}
	}
	if cfm.Name() != "a bullet" || brl.Name() != cfm.Name() || brl.Source() != cfm.Source() || !brl.HasBulletLength() {
		t.Errorf("metadata differs")
	}
}

// A table built from a BC profile is a drg file like any other: writing it out and reading it back
// gives the same curve, the same effective ballistic coefficient and the same trajectory.
func TestDrgBuildSaveOpenProducesTheSameTrajectory(t *testing.T) {
	table := buildSample(t, externalballistics.DragTableG7, []externalballistics.BcAtMach{
		externalballistics.CreateBcAtMach(0.8, 0.21),
		externalballistics.CreateBcAtMach(1.6, 0.23),
		externalballistics.CreateBcAtMach(3.0, 0.25),
	})

	var buf bytes.Buffer
	if err := table.Write(&buf); err != nil {
		t.Fatal(err)
	}
	if !strings.HasPrefix(buf.String(), "CFM,sample,") {
		t.Errorf("Write must produce a CFM header, got %q", strings.SplitN(buf.String(), "\n", 2)[0])
	}
	reopened, err := externalballistics.ReadDrgDragTable(&buf)
	if err != nil {
		t.Fatal(err)
	}

	// the curve itself survives exactly - the values are written in the shortest round-trip form
	a, b := table.DataPoints(), reopened.DataPoints()
	if len(a) != len(b) {
		t.Fatalf("point count %d vs %d", len(a), len(b))
	}
	for i := range a {
		if a[i] != b[i] {
			t.Errorf("point %d: %v vs %v", i, a[i], b[i])
		}
	}
	if reopened.Name() != "sample" || reopened.Source() != "unit-test" {
		t.Errorf("metadata: name %q source %q", reopened.Name(), reopened.Source())
	}
	assertEqual(t, reopened.BulletLength().In(unit.DistanceMeter), drgSampleLength.In(unit.DistanceMeter), 1e-12, "length")

	builtProjectile, _ := table.CreateProjectile()
	loadedProjectile, err := reopened.CreateProjectile()
	if err != nil {
		t.Fatal(err)
	}
	assertEqual(t, loadedProjectile.GetBallisticCoefficient(), builtProjectile.GetBallisticCoefficient(), 1e-9, "effective BC")

	built := drgTrajectory(t, builtProjectile)
	loaded := drgTrajectory(t, loadedProjectile)
	for i := range built {
		assertEqual(t, loaded[i].Velocity().In(unit.VelocityFPS), built[i].Velocity().In(unit.VelocityFPS), 1e-6, "velocity")
		assertEqual(t, loaded[i].Drop().In(unit.DistanceInch), built[i].Drop().In(unit.DistanceInch), 1e-6, "drop")
	}
}

func TestDrgSaveToFileRoundTrips(t *testing.T) {
	table := buildSample(t, externalballistics.DragTableG1, []externalballistics.BcAtMach{
		externalballistics.CreateBcAtMach(0.0, 0.30),
		externalballistics.CreateBcAtMach(1.0, 0.28),
		externalballistics.CreateBcAtMach(3.0, 0.33),
	})
	dir, err := ioutil.TempDir("", "drg")
	if err != nil {
		t.Fatal(err)
	}
	defer os.RemoveAll(dir)
	path := filepath.Join(dir, "table.drg")
	if err := table.Save(path); err != nil {
		t.Fatal(err)
	}
	reopened, err := externalballistics.OpenDrgDragTable(path)
	if err != nil {
		t.Fatal(err)
	}
	a, b := table.DataPoints(), reopened.DataPoints()
	for i := range a {
		assertEqual(t, b[i].A, a[i].A, 1e-9, "mach")
		assertEqual(t, b[i].B, a[i].B, 1e-9, "cd")
	}
	if reopened.Name() != "sample" {
		t.Errorf("name %q", reopened.Name())
	}
}

// A real BRL radar file holds the projectile's physical drag coefficient and is run with a form factor
// of one; inverting it into a BC-vs-Mach profile and feeding that back through the factory must return
// the very same curve. If Build were on any other scale this could not hold.
func TestDrgRealFileInvertsAndRebuildsToTheSameCurve(t *testing.T) {
	file, err := externalballistics.OpenDrgDragTable("testdata/drg/sierra_168_brl.drg")
	if err != nil {
		t.Fatal(err)
	}
	projectile, err := file.CreateProjectile()
	if err != nil {
		t.Fatal(err)
	}
	sd := file.Weight().In(unit.WeightGrain) / 7000.0 / math.Pow(file.Diameter().In(unit.DistanceInch), 2)
	assertEqual(t, projectile.GetBallisticCoefficient(), sd, 1e-12, "the file's effective BC is its sectional density")

	g7 := buildSample(t, externalballistics.DragTableG7, []externalballistics.BcAtMach{externalballistics.CreateBcAtMach(0, drgSampleSd)})
	points := file.DataPoints()
	machMax := points[len(points)-1].A
	knots := make([]externalballistics.BcAtMach, 0, len(g7.DataPoints()))
	nodes := make([]float64, 0, len(g7.DataPoints()))
	for _, p := range g7.DataPoints() { // flat BC = SD => Cd_base on the G7 grid
		if p.A <= 0 || p.A > machMax {
			continue
		}
		knots = append(knots, externalballistics.CreateBcAtMach(p.A, sd*p.B/file.DragCoefficient(p.A)))
		nodes = append(nodes, p.A)
	}
	if len(knots) <= 20 {
		t.Fatalf("the sample file spans a usable Mach range, got %d knots", len(knots))
	}
	rebuilt, err := externalballistics.BuildDrgDragTable(file.Name(), file.Weight(), file.Diameter(), externalballistics.DragTableG7, knots)
	if err != nil {
		t.Fatal(err)
	}
	for _, m := range nodes {
		expected := file.DragCoefficient(m)
		assertEqual(t, rebuilt.DragCoefficient(m), expected, math.Abs(expected)*1e-9, "cd")
	}
}

// A third-party drg file must drive a physically correct trajectory: the Sierra 168 gr MatchKing BRL
// radar table against the bullet's published G7 BC of 0.218 (.NET RealDrgFile_TrajectoryMatchesPublishedBc).
// Pairing the file's physical Cd with anything other than its form factor of one is a factor-of-4 error.
func TestDrgRealFileTrajectoryMatchesPublishedBc(t *testing.T) {
	file, err := externalballistics.OpenDrgDragTable("testdata/drg/sierra_168_brl.drg")
	if err != nil {
		t.Fatal(err)
	}
	radarProjectile, err := file.CreateProjectile()
	if err != nil {
		t.Fatal(err)
	}
	g7Bc, _ := externalballistics.CreateBallisticCoefficient(0.218, externalballistics.DragTableG7)
	g7Projectile := externalballistics.CreateProjectileWithDimensions(g7Bc, file.Diameter(), file.BulletLength(), file.Weight())

	radar := drgTrajectory(t, radarProjectile)
	g7 := drgTrajectory(t, g7Projectile)
	for i := range g7 {
		expected := g7[i].Velocity().In(unit.VelocityFPS)
		assertEqual(t, radar[i].Velocity().In(unit.VelocityFPS), expected, expected*0.0075, "velocity")
		yards := g7[i].TravelledDistance().In(unit.DistanceYard)
		if yards <= 0 {
			continue
		}
		assertEqual(t, radar[i].Drop().In(unit.DistanceInch), g7[i].Drop().In(unit.DistanceInch), inchTol(0.35, yards), "drop")
	}
}
