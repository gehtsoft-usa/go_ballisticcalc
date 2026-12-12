package externalballistics

import (
	"fmt"
	"sort"

	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// RadarReading is a single downrange velocity measurement (typical Doppler radar output)
type RadarReading struct {
	distance unit.Distance
	velocity unit.Velocity
}

// CreateRadarReading creates a radar reading: the velocity measured at the distance from the muzzle
func CreateRadarReading(distance unit.Distance, velocity unit.Velocity) RadarReading {
	return RadarReading{distance: distance, velocity: velocity}
}

// Distance returns the distance from the muzzle at which the velocity was measured
func (v RadarReading) Distance() unit.Distance { return v.distance }

// Velocity returns the measured velocity
func (v RadarReading) Velocity() unit.Velocity { return v.velocity }

// CreateRadarDragTable builds a custom drag table from downrange velocity measurements (Doppler radar
// data) and the bullet weight and diameter.
//
// At each interval the retardation is recovered from the velocity decay and converted to a drag
// coefficient against Mach, inverting the engine's own drag law, so the table reproduces the measured
// velocities. The result holds the physical drag coefficient like a loaded .drg file (it is run with a
// form factor of one, see DrgDragTable.CreateProjectile) and is valid over the Mach range the data spans.
//
// The data is assumed to be flat fire in still air, so the whole speed change is drag. Provide the
// atmosphere the data was taken in. At least three readings are required; the velocity must strictly
// decrease with the distance. name defaults to "radar" and source to "radar data"; the bullet length
// (zero when unknown) is not used by the curve, but it enables spin drift and aerodynamic jump and is
// stored in the .drg file.
func CreateRadarDragTable(readings []RadarReading, weight unit.Weight, diameter unit.Distance, atmosphere Atmosphere,
	name string, length unit.Distance, source string) (DrgDragTable, error) {
	weightGrains := weight.In(unit.WeightGrain)
	diameterInch := diameter.In(unit.DistanceInch)
	if !(weightGrains > 0) {
		return DrgDragTable{}, fmt.Errorf("CreateRadarDragTable: the bullet weight must be positive")
	}
	if !(diameterInch > 0) {
		return DrgDragTable{}, fmt.Errorf("CreateRadarDragTable: the bullet diameter must be positive")
	}
	if len(readings) < 3 {
		return DrgDragTable{}, fmt.Errorf("CreateRadarDragTable: at least three radar readings are required")
	}
	sorted := make([]RadarReading, len(readings))
	copy(sorted, readings)
	sort.SliceStable(sorted, func(i, j int) bool {
		return sorted[i].distance.In(unit.DistanceMeter) < sorted[j].distance.In(unit.DistanceMeter)
	})

	// The density ratio and the speed of sound are taken at the shot altitude and held constant over
	// the (flat, short) measured span, matching how the engine evaluates them along a level path.
	densityFactor, soundFps := atmosphere.getDensityFactorAndMachForAltitude(atmosphere.Altitude().In(unit.DistanceFoot))

	// The sectional density is the ballistic coefficient a form factor of one resolves to; the drag
	// law is retardation = PIR * (1/SD) * densityFactor * Cd * v^2, so Cd = R * SD / (PIR * df * v^2).
	sectionalDensity := weightGrains / 7000.0 / (diameterInch * diameterInch)
	points := make([]DataPoint, 0, len(sorted)-1)
	for i := 0; i < len(sorted)-1; i++ {
		x1 := sorted[i].distance.In(unit.DistanceFoot)
		x2 := sorted[i+1].distance.In(unit.DistanceFoot)
		v1 := sorted[i].velocity.In(unit.VelocityFPS)
		v2 := sorted[i+1].velocity.In(unit.VelocityFPS)
		if !(x2 > x1) {
			return DrgDragTable{}, fmt.Errorf("CreateRadarDragTable: radar readings must be at distinct, increasing distances")
		}
		if !(v2 < v1) {
			return DrgDragTable{}, fmt.Errorf("CreateRadarDragTable: the velocity must strictly decrease with the distance (flat fire, still air)")
		}
		vMid := 0.5 * (v1 + v2)
		retardation := -vMid * (v2 - v1) / (x2 - x1) // ft/s², positive
		points = append(points, DataPoint{
			A: vMid / soundFps,
			B: retardation * sectionalDensity / (PIR * densityFactor * vMid * vMid),
		})
	}

	if name == "" {
		name = "radar"
	}
	if source == "" {
		source = "radar data"
	}
	return CreateDrgDragTableWithMetadata(points, name, weight, diameter, length, source)
}
