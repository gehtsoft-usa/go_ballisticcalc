package externalballistics

import (
	"math"

	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// Timespan keeps the amount of time spent
type Timespan struct {
	time float64
}

// CreateTimespan creates a time span of the number of seconds specified
func CreateTimespan(seconds float64) Timespan {
	return Timespan{time: seconds}
}

// TotalSeconds returns the total number of seconds
func (v Timespan) TotalSeconds() float64 {
	return v.time
}

// Seconds return the whole number of the seconds
func (v Timespan) Seconds() float64 {
	return math.Mod(math.Floor(v.time), 60)
}

// Minutes return the whole number of minutes
func (v Timespan) Minutes() float64 {
	return math.Mod(math.Floor(v.time/60), 60)
}

// TrajectoryData structure keeps information about one point of the trajectory.
type TrajectoryData struct {
	time                     Timespan
	travelDistance           unit.Distance
	travelDistanceFlat       unit.Distance
	velocity                 unit.Velocity
	mach                     float64
	drop                     unit.Distance
	dropFlat                 unit.Distance
	dropAdjustment           unit.Angular
	windage                  unit.Distance
	windageAdjustment        unit.Angular
	lineOfSightElevation     unit.Distance
	lineOfDepartureElevation unit.Distance
	energy                   unit.Energy
	optimalGameWeight        unit.Weight
	gyroscopicStability      float64
	hasGyroscopicStability   bool
}

// Time return the amount of time spent since the shot moment
func (v TrajectoryData) Time() Timespan {
	return v.time
}

// TravelledDistance returns the distance measured between the muzzle and the projection of the current bullet position to
// the line between the muzzle and the target (along line of sight)
func (v TrajectoryData) TravelledDistance() unit.Distance {
	return v.travelDistance
}

// TravelledDistanceFlat returns the distance traveled along surface from the muzzle
func (v TrajectoryData) TravelledDistanceFlat() unit.Distance {
	return v.travelDistanceFlat
}

// Velocity returns the current projectile velocity
func (v TrajectoryData) Velocity() unit.Velocity {
	return v.velocity
}

// MachVelocity returns the proportion between the current projectile velocity and the speed of the sound
func (v TrajectoryData) MachVelocity() float64 {
	return v.mach
}

// Drop returns the shorted distance between the projectile and the shot line (relative to line of sight)
//
// The positive value means the the projectile is above this line and the negative value means that the projectile
// is below this line
func (v TrajectoryData) Drop() unit.Distance {
	return v.drop
}

// DropFlat returns the drop relative to muzzle (vertical distance from muzzle level)
func (v TrajectoryData) DropFlat() unit.Distance {
	return v.dropFlat
}

// DropAdjustment returns the angle between the shot line and the line from the muzzle to the current projectile position
// in the plane perpendicular to the ground
func (v TrajectoryData) DropAdjustment() unit.Angular {
	return v.dropAdjustment
}

// Windage returns the distance to which the projectile is displaced by wind
func (v TrajectoryData) Windage() unit.Distance {
	return v.windage
}

// WindageAdjustment returns the angle between the shot line and the line from the muzzle to the current projectile position
// in the place parallel to the ground
func (v TrajectoryData) WindageAdjustment() unit.Angular {
	return v.windageAdjustment
}

// Energy returns the kinetic energy of the projectile
func (v TrajectoryData) Energy() unit.Energy {
	return v.energy
}

// OptimalGameWeight returns the weight of game to which a kill shot is
// probable with the kinetic energy that the projectile currently  have
func (v TrajectoryData) OptimalGameWeight() unit.Weight {
	return v.optimalGameWeight
}

// LineOfSightElevation returns the difference between the line of sight and the altitude of the muzzle
func (v TrajectoryData) LineOfSightElevation() unit.Distance {
	return v.lineOfSightElevation
}

// LineOfDepartureElevation returns the difference between the line of departure and the altitude of the muzzle
func (v TrajectoryData) LineOfDepartureElevation() unit.Distance {
	return v.lineOfDepartureElevation
}

// GyroscopicStability returns the gyroscopic (Miller) stability factor at this point.
//
// It grows downrange as the velocity falls, because spin decays more slowly than speed. The value is
// meaningful only when HasGyroscopicStability returns true, i.e. when the rifling twist and the bullet
// dimensions were supplied.
func (v TrajectoryData) GyroscopicStability() float64 {
	return v.gyroscopicStability
}

// HasGyroscopicStability returns the flag indicating whether the gyroscopic stability factor is calculated
func (v TrajectoryData) HasGyroscopicStability() bool {
	return v.hasGyroscopicStability
}
