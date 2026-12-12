package externalballistics

import (
	"fmt"

	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// PointBlankAimCenter is the hold on the center of the vital zone: the corridor straddles the line of
// sight (plus/minus a half of the zone)
const PointBlankAimCenter byte = 1

// PointBlankAimBottom is the hold on the bottom of the vital zone: the corridor sits above the line of
// sight (from 0 to the zone size)
const PointBlankAimBottom byte = 2

// PointBlankRangeResult keeps the result of the point-blank range analysis
type PointBlankRangeResult struct {
	minimumRange, maximumRange            unit.Distance
	maximumOrdinate, maximumOrdinateRange unit.Distance
	nearZero, farZero                     unit.Distance
	hasNearZero, hasFarZero               bool
}

// MinimumRange returns the range at which the trajectory enters the vital zone corridor
func (v PointBlankRangeResult) MinimumRange() unit.Distance { return v.minimumRange }

// MaximumRange returns the last range at which the trajectory is still inside the corridor (the
// maximum point-blank range)
func (v PointBlankRangeResult) MaximumRange() unit.Distance { return v.maximumRange }

// DangerSpace returns the length of the corridor (maximum range minus minimum range)
func (v PointBlankRangeResult) DangerSpace() unit.Distance {
	return unit.MustCreateDistance(v.maximumRange.In(unit.DistanceMeter)-v.minimumRange.In(unit.DistanceMeter), unit.DistanceMeter)
}

// MaximumOrdinate returns the highest point of the trajectory above the line of sight
func (v PointBlankRangeResult) MaximumOrdinate() unit.Distance { return v.maximumOrdinate }

// MaximumOrdinateRange returns the range of the highest point of the trajectory
func (v PointBlankRangeResult) MaximumOrdinateRange() unit.Distance { return v.maximumOrdinateRange }

// HasNearZero returns the flag indicating whether the trajectory crosses the line of sight on the way up
func (v PointBlankRangeResult) HasNearZero() bool { return v.hasNearZero }

// NearZero returns the first range at which the trajectory reaches the line of sight (valid when HasNearZero)
func (v PointBlankRangeResult) NearZero() unit.Distance { return v.nearZero }

// HasFarZero returns the flag indicating whether the trajectory crosses the line of sight on the way down
func (v PointBlankRangeResult) HasFarZero() bool { return v.hasFarZero }

// FarZero returns the first range beyond the peak at which the trajectory is below the line of sight
// (valid when HasFarZero)
func (v PointBlankRangeResult) FarZero() unit.Distance { return v.farZero }

// AnalyzePointBlankRange finds the point-blank range of a trajectory: the span of ranges over which
// the trajectory stays inside a vital zone of the size specified, held as aim specifies
// (PointBlankAimCenter or PointBlankAimBottom).
//
// The resolution of the result is the step of the trajectory; calculate it with a fine step (e.g. 5
// yards) and far enough for the trajectory to leave the corridor. The rows of a trajectory which ended
// early (zero-valued) are ignored.
func AnalyzePointBlankRange(trajectory []TrajectoryData, vitalZoneSize unit.Distance, aim byte) (PointBlankRangeResult, error) {
	size := vitalZoneSize.In(unit.DistanceMeter)
	if !(size > 0) {
		return PointBlankRangeResult{}, fmt.Errorf("AnalyzePointBlankRange: the vital zone size must be positive")
	}
	lower, upper := -size/2, size/2
	if aim == PointBlankAimBottom {
		lower, upper = 0, size
	}

	r := make([]float64, 0, len(trajectory))
	d := make([]float64, 0, len(trajectory))
	for i, p := range trajectory {
		if i > 0 && !(p.TravelledDistance().In(unit.DistanceMeter) > 0) {
			continue
		}
		r = append(r, p.TravelledDistance().In(unit.DistanceMeter))
		d = append(d, p.Drop().In(unit.DistanceMeter))
	}
	if len(r) < 2 {
		return PointBlankRangeResult{}, fmt.Errorf("AnalyzePointBlankRange: the trajectory has too few points to analyze")
	}

	peak := 0
	for i := 1; i < len(d); i++ {
		if d[i] > d[peak] {
			peak = i
		}
	}
	if d[peak] < lower {
		return PointBlankRangeResult{}, fmt.Errorf("AnalyzePointBlankRange: the trajectory never rises into the vital zone corridor")
	}

	minIdx := -1
	for i := range d {
		if d[i] >= lower && d[i] <= upper {
			minIdx = i
			break
		}
	}
	if minIdx < 0 {
		return PointBlankRangeResult{}, fmt.Errorf("AnalyzePointBlankRange: the trajectory never enters the corridor")
	}
	maxIdx := minIdx
	for maxIdx+1 < len(d) && d[maxIdx+1] >= lower && d[maxIdx+1] <= upper {
		maxIdx++
	}
	if maxIdx == len(d)-1 {
		return PointBlankRangeResult{}, fmt.Errorf("AnalyzePointBlankRange: the trajectory does not extend past the point-blank corridor; calculate it to a longer range")
	}

	meters := func(x float64) unit.Distance { return unit.MustCreateDistance(x, unit.DistanceMeter) }
	result := PointBlankRangeResult{
		minimumRange:         meters(r[minIdx]),
		maximumRange:         meters(r[maxIdx]),
		maximumOrdinate:      meters(d[peak]),
		maximumOrdinateRange: meters(r[peak]),
	}
	for i := 0; i <= peak; i++ {
		if d[i] >= 0 {
			result.nearZero, result.hasNearZero = meters(r[i]), true
			break
		}
	}
	for i := peak + 1; i < len(d); i++ {
		if d[i] < 0 {
			result.farZero, result.hasFarZero = meters(r[i]), true
			break
		}
	}
	return result, nil
}
