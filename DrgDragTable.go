package externalballistics

import (
	"bufio"
	"fmt"
	"io"
	"os"
	"sort"
	"strconv"
	"strings"

	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// BcAtMach is a single knot (a Mach number and the effective ballistic coefficient at it) of a
// multi-BC profile. It is consumed by BuildDrgDragTable to synthesize a custom (GC) drag curve.
type BcAtMach struct {
	// mach is the Mach number at which the ballistic coefficient is specified
	mach float64
	// bc is the effective ballistic coefficient at that Mach, relative to the base drag curve
	bc float64
}

// CreateBcAtMach creates a knot of a multi-BC profile.
//
// mach - the Mach number (must be non-negative).
//
// bc - the effective ballistic coefficient at that Mach (must be positive).
func CreateBcAtMach(mach float64, bc float64) BcAtMach {
	return BcAtMach{mach: mach, bc: bc}
}

// Mach returns the Mach number of the knot
func (v BcAtMach) Mach() float64 {
	return v.mach
}

// Bc returns the effective ballistic coefficient of the knot
func (v BcAtMach) Bc() float64 {
	return v.bc
}

// DrgDragTable holds a custom (GC) drag table: a set of (Mach, drag coefficient) data points plus
// optional projectile metadata. It can be synthesized from a multi-BC profile (BuildDrgDragTable),
// loaded from a .drg file (OpenDrgDragTable / ReadDrgDragTable) or built from measured data
// (CreateDrgDragTable, CreateDrgDragTableWithMetadata), and saved to a .drg file (Save / Write).
//
// The table holds the projectile's own (physical) drag coefficient, the quantity a .drg file stores,
// so it is run with a form factor of one (see FormFactorBallisticCoefficient and CreateProjectile).
type DrgDragTable struct {
	dataPoints  []DataPoint
	curve       []CurvePoint
	name        string
	weight      unit.Weight
	diameter    unit.Distance
	length      unit.Distance
	hasLength   bool
	source      string
	hasMetadata bool
}

// cDrgDefaultSource is the data source reported for a table loaded from a file without one
const cDrgDefaultSource = "drg file"

// CreateDrgDragTable builds a custom drag table from a set of (Mach, drag coefficient) data points.
// The points are copied and sorted ascending by Mach. At least two points are required.
func CreateDrgDragTable(dataPoints []DataPoint) (DrgDragTable, error) {
	if len(dataPoints) < 2 {
		return DrgDragTable{}, fmt.Errorf("DrgDragTable: at least two data points are required")
	}
	points := make([]DataPoint, len(dataPoints))
	copy(points, dataPoints)
	sort.Slice(points, func(i, j int) bool { return points[i].A < points[j].A })
	return DrgDragTable{
		dataPoints: points,
		curve:      CalculateCurve(points),
	}, nil
}

// CreateDrgDragTableWithMetadata builds a custom drag table from a set of (Mach, drag coefficient)
// data points measured for a projectile, together with the metadata a .drg file header carries.
//
// name - the projectile name; weight and diameter - the projectile weight and diameter;
// length - the bullet length (zero when unknown); source - the source of the data ("drg file" when empty).
func CreateDrgDragTableWithMetadata(dataPoints []DataPoint, name string, weight unit.Weight, diameter unit.Distance, length unit.Distance, source string) (DrgDragTable, error) {
	table, err := CreateDrgDragTable(dataPoints)
	if err != nil {
		return DrgDragTable{}, err
	}
	table.name = name
	table.weight = weight
	table.diameter = diameter
	table.hasMetadata = true
	table = table.WithBulletLength(length)
	return table.WithSource(source), nil
}

// BuildDrgDragTable synthesizes a custom (GC) drag table from a standard base table and a multi-BC
// profile that varies with Mach.
//
// The synthesized curve is the projectile's own drag coefficient, Cd(M) = Cd_base(M) / BC(M) * SD,
// evaluated on the base table's own Mach grid, where SD is the sectional density of the bullet. It is
// the quantity a .drg file stores, so the table is interchangeable with a loaded one: it survives a
// Save/Open round trip and is run with a form factor of one (FormFactorBallisticCoefficient,
// CreateProjectile). BC(M) is interpolated piecewise-linearly between the Mach-sorted knots, with
// flat extrapolation outside the knot range.
//
// name - the projectile name (metadata).
//
// weight, diameter - the bullet weight and diameter; both must be positive, they set the scale of the curve.
//
// baseTable - a standard drag table id (G1, G7, ...); it must not be GC.
//
// bcCurve - the multi-BC profile, at least one knot, in any order (sorted internally). Every Bc must be positive.
func BuildDrgDragTable(name string, weight unit.Weight, diameter unit.Distance, baseTable byte, bcCurve []BcAtMach) (DrgDragTable, error) {
	if baseTable == DragTableGC {
		return DrgDragTable{}, fmt.Errorf("DrgDragTable: the base table must be a standard drag curve, not GC")
	}
	if len(bcCurve) < 1 {
		return DrgDragTable{}, fmt.Errorf("DrgDragTable: at least one BC knot is required")
	}

	// the sectional density puts the curve on the physical scale that a drg file uses, so the
	// weight and the diameter are as much an input as the BC profile itself
	weightGrains := weight.In(unit.WeightGrain)
	diameterInch := diameter.In(unit.DistanceInch)
	if !(weightGrains > 0) {
		return DrgDragTable{}, fmt.Errorf("DrgDragTable: the bullet weight must be positive")
	}
	if !(diameterInch > 0) {
		return DrgDragTable{}, fmt.Errorf("DrgDragTable: the bullet diameter is required to scale the drag curve")
	}
	sectionalDensity := weightGrains / 7000.0 / (diameterInch * diameterInch)

	base, err := standardDragTable(baseTable)
	if err != nil {
		return DrgDragTable{}, err
	}

	knots := make([]BcAtMach, len(bcCurve))
	copy(knots, bcCurve)
	sort.Slice(knots, func(i, j int) bool { return knots[i].mach < knots[j].mach })
	for _, k := range knots {
		if k.bc <= 0 {
			return DrgDragTable{}, fmt.Errorf("DrgDragTable: the ballistic coefficient must be positive")
		}
	}

	points := make([]DataPoint, len(base))
	for i := range base {
		mach := base[i].A
		bc := interpolateBc(knots, mach)
		points[i] = DataPoint{A: mach, B: base[i].B / bc * sectionalDensity}
	}
	return CreateDrgDragTableWithMetadata(points, name, weight, diameter, unit.Distance{}, "bc curve")
}

// interpolateBc evaluates BC(M) for a Mach-sorted set of knots: piecewise-linear between knots with
// flat extrapolation beyond the end knots.
func interpolateBc(knots []BcAtMach, mach float64) float64 {
	if mach <= knots[0].mach {
		return knots[0].bc
	}
	last := len(knots) - 1
	if mach >= knots[last].mach {
		return knots[last].bc
	}
	for i := 1; i < len(knots); i++ {
		if mach <= knots[i].mach {
			a := knots[i-1]
			b := knots[i]
			t := (mach - a.mach) / (b.mach - a.mach)
			return a.bc + t*(b.bc-a.bc)
		}
	}
	return knots[last].bc
}

// BallisticCoefficient creates a ballistic coefficient that uses this custom (GC) drag table.
//
// The table holds the projectile's physical drag coefficient, so it is normally run with a form factor
// of one (see FormFactorBallisticCoefficient), which resolves to the bullet's sectional density.
func (t DrgDragTable) BallisticCoefficient(value float64, valueType byte) (BallisticCoefficient, error) {
	if value <= 0 {
		return BallisticCoefficient{}, fmt.Errorf("BallisticCoefficient: Drag coefficient must be greater than zero")
	}
	if valueType != BC && valueType != FF {
		return BallisticCoefficient{}, fmt.Errorf("BallisticCoefficient: The value type must be either BC or FF")
	}
	points := t.dataPoints
	curve := t.curve
	drag := func(mach float64) float64 {
		return CalculateByCurve(points, curve, mach)
	}
	return BallisticCoefficient{
		value:     value,
		valueType: valueType,
		table:     DragTableGC,
		drag:      drag,
	}, nil
}

// FormFactorBallisticCoefficient creates the ballistic coefficient the table is run with: a form
// factor of one on this custom (GC) drag table. The projectile must carry its weight and diameter.
func (t DrgDragTable) FormFactorBallisticCoefficient() (BallisticCoefficient, error) {
	return t.BallisticCoefficient(1, FF)
}

// CreateProjectile creates the projectile described by the table metadata, paired with the form
// factor of one the table is run with. The bullet length, when the table carries it, makes the
// projectile dimensioned (spin drift and aerodynamic jump are then calculated with a rifling twist).
func (t DrgDragTable) CreateProjectile() (Projectile, error) {
	if !t.hasMetadata || !(t.weight.In(unit.WeightGrain) > 0) || !(t.diameter.In(unit.DistanceInch) > 0) {
		return Projectile{}, fmt.Errorf("DrgDragTable: the bullet weight and diameter are required to create the projectile")
	}
	bc, err := t.FormFactorBallisticCoefficient()
	if err != nil {
		return Projectile{}, err
	}
	if t.hasLength {
		return CreateProjectileWithDimensions(bc, t.diameter, t.length, t.weight), nil
	}
	return Projectile{ballisticCoefficient: bc, weight: t.weight, bulletDiameter: t.diameter}, nil
}

// DragCoefficient returns the drag coefficient of the table at the Mach number specified
func (t DrgDragTable) DragCoefficient(mach float64) float64 {
	return CalculateByCurve(t.dataPoints, t.curve, mach)
}

// DataPoints returns the (Mach, drag coefficient) data points of the table (sorted ascending by Mach)
func (t DrgDragTable) DataPoints() []DataPoint {
	return t.dataPoints
}

// HasMetadata returns true if the table carries projectile metadata (name/weight/diameter), e.g. when
// loaded from a .drg file or built for a projectile.
func (t DrgDragTable) HasMetadata() bool {
	return t.hasMetadata
}

// Name returns the projectile/table name from the metadata (empty when HasMetadata is false)
func (t DrgDragTable) Name() string {
	return t.name
}

// Weight returns the projectile weight from the metadata (zero when HasMetadata is false)
func (t DrgDragTable) Weight() unit.Weight {
	return t.weight
}

// Diameter returns the projectile diameter from the metadata (zero when HasMetadata is false)
func (t DrgDragTable) Diameter() unit.Distance {
	return t.diameter
}

// HasBulletLength returns true if the table carries the bullet length (the 5th field of a .drg header)
func (t DrgDragTable) HasBulletLength() bool {
	return t.hasLength
}

// BulletLength returns the bullet length from the metadata (zero when HasBulletLength is false)
func (t DrgDragTable) BulletLength() unit.Distance {
	return t.length
}

// Source returns the source of the data (the 6th field of a .drg header)
func (t DrgDragTable) Source() string {
	return t.source
}

// WithBulletLength returns a copy of the table with the bullet length set; a zero or negative length
// clears it.
func (t DrgDragTable) WithBulletLength(length unit.Distance) DrgDragTable {
	if length.In(unit.DistanceMeter) > 0 {
		t.length = length
		t.hasLength = true
	} else {
		t.length = unit.Distance{}
		t.hasLength = false
	}
	return t
}

// WithSource returns a copy of the table with the source of the data set ("drg file" when empty)
func (t DrgDragTable) WithSource(source string) DrgDragTable {
	source = strings.TrimSpace(source)
	if source == "" {
		source = cDrgDefaultSource
	}
	t.source = source
	return t
}

// OpenDrgDragTable loads a custom drag table from a .drg file (CFM/BRL format).
func OpenDrgDragTable(fileName string) (DrgDragTable, error) {
	f, err := os.Open(fileName)
	if err != nil {
		return DrgDragTable{}, err
	}
	defer f.Close()
	return ReadDrgDragTable(f)
}

// ReadDrgDragTable loads a custom drag table from a reader over the .drg (CFM/BRL) format.
//
// The header line is comma-separated: CFM or BRL, the name, the weight (kg), the diameter (m) and,
// optionally, the bullet length (m, zero when unknown) and the source of the data. Each subsequent
// data line holds two whitespace-separated numbers: the drag coefficient first and the Mach number second;
// lines that do not hold exactly two values are skipped.
func ReadDrgDragTable(reader io.Reader) (DrgDragTable, error) {
	scanner := bufio.NewScanner(reader)

	var points []DataPoint
	var header drgHeader
	var headerParsed bool
	var err error

	for scanner.Scan() {
		line := strings.TrimSpace(scanner.Text())
		if line == "" {
			continue
		}

		if !headerParsed {
			if header, err = parseDrgHeader(line); err != nil {
				return DrgDragTable{}, err
			}
			headerParsed = true
			continue
		}

		fields := strings.Fields(line)
		if len(fields) != 2 {
			continue
		}
		cd, errCd := strconv.ParseFloat(fields[0], 64)
		mach, errMach := strconv.ParseFloat(fields[1], 64)
		if errCd != nil || errMach != nil {
			return DrgDragTable{}, fmt.Errorf("ReadDrgDragTable: invalid data point %q", line)
		}
		points = append(points, DataPoint{A: mach, B: cd})
	}

	if err = scanner.Err(); err != nil {
		return DrgDragTable{}, err
	}
	if !headerParsed {
		return DrgDragTable{}, fmt.Errorf("ReadDrgDragTable: empty or missing header")
	}
	if len(points) < 2 {
		return DrgDragTable{}, fmt.Errorf("ReadDrgDragTable: at least two data points are required, got %d", len(points))
	}
	return CreateDrgDragTableWithMetadata(points, header.name, header.weight, header.diameter, header.length, header.source)
}

// drgHeader is the metadata of a .drg file header
type drgHeader struct {
	name, source     string
	weight           unit.Weight
	diameter, length unit.Distance
}

// parseDrgHeader parses the header line of a .drg file: CFM or BRL, the name, the weight (kg), the
// diameter (m) and, optionally, the bullet length (m, zero when unknown) and the source of the data.
func parseDrgHeader(line string) (drgHeader, error) {
	parts := strings.Split(line, ",")
	if len(parts) < 4 {
		return drgHeader{}, fmt.Errorf("ReadDrgDragTable: the header must have at least 4 values")
	}
	tag := strings.TrimSpace(parts[0])
	if tag != "CFM" && tag != "BRL" {
		return drgHeader{}, fmt.Errorf("ReadDrgDragTable: only CFM or BRL drg files are supported")
	}
	w, errW := strconv.ParseFloat(strings.TrimSpace(parts[2]), 64)
	d, errD := strconv.ParseFloat(strings.TrimSpace(parts[3]), 64)
	if errW != nil || errD != nil {
		return drgHeader{}, fmt.Errorf("ReadDrgDragTable: invalid weight or diameter in the header")
	}
	header := drgHeader{
		name:     strings.TrimSpace(parts[1]),
		weight:   unit.MustCreateWeight(w, unit.WeightKilogram),
		diameter: unit.MustCreateDistance(d, unit.DistanceMeter),
	}
	if len(parts) > 4 {
		if l, errL := strconv.ParseFloat(strings.TrimSpace(parts[4]), 64); errL == nil && l > 0 {
			header.length = unit.MustCreateDistance(l, unit.DistanceMeter)
		}
	}
	if len(parts) > 5 {
		header.source = parts[5]
	}
	return header, nil
}

// Save writes the table to a .drg file (CFM format), see Write.
func (t DrgDragTable) Save(fileName string) error {
	f, err := os.Create(fileName)
	if err != nil {
		return err
	}
	if err = t.Write(f); err != nil {
		f.Close()
		return err
	}
	return f.Close()
}

// Write writes the table in the .drg (CFM) format: the header (name, weight in kg, diameter in m,
// bullet length in m or 0, source) followed by one "drag-coefficient mach" line per point. The values
// are written in their shortest round-trip form, so the table reads back exactly.
func (t DrgDragTable) Write(writer io.Writer) error {
	name := t.name
	if name == "" {
		name = "custom"
	}
	name = strings.Replace(name, ",", " ", -1)
	source := strings.TrimSpace(strings.Replace(t.source, ",", " ", -1))
	var weightKg, diameterM, lengthM float64
	if t.hasMetadata {
		weightKg = t.weight.In(unit.WeightKilogram)
		diameterM = t.diameter.In(unit.DistanceMeter)
	}
	if t.hasLength {
		lengthM = t.length.In(unit.DistanceMeter)
	}

	w := bufio.NewWriter(writer)
	if _, err := fmt.Fprintf(w, "CFM,%s,%s,%s,%s,%s\n", name, formatDrgNumber(weightKg), formatDrgNumber(diameterM), formatDrgNumber(lengthM), source); err != nil {
		return err
	}
	for _, p := range t.dataPoints {
		if _, err := fmt.Fprintf(w, "%s %s\n", formatDrgNumber(p.B), formatDrgNumber(p.A)); err != nil {
			return err
		}
	}
	return w.Flush()
}

func formatDrgNumber(x float64) string {
	return strconv.FormatFloat(x, 'g', -1, 64)
}
