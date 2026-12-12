package externalballistics

import "github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"

// ZeroCalculatedParameters keeps the barrel adjustments produced by a zeroing calculation
// (TrajectoryCalculator.CalculateZeroParameters). Transfer them onto a shot with ShotParameters.Apply.
type ZeroCalculatedParameters struct {
	zeroDropAdjustment    unit.Angular
	zeroWindageAdjustment unit.Angular
}

// CreateZeroCalculatedParameters creates the zeroing adjustments
//
// zeroDropAdjustment - the vertical barrel elevation, positive points the barrel up
//
// zeroWindageAdjustment - the horizontal barrel angle, positive tilts the barrel left
func CreateZeroCalculatedParameters(zeroDropAdjustment unit.Angular, zeroWindageAdjustment unit.Angular) ZeroCalculatedParameters {
	return ZeroCalculatedParameters{
		zeroDropAdjustment:    zeroDropAdjustment,
		zeroWindageAdjustment: zeroWindageAdjustment,
	}
}

// ZeroDropAdjustment returns the vertical barrel elevation established by zeroing (positive points the barrel up)
func (v ZeroCalculatedParameters) ZeroDropAdjustment() unit.Angular {
	return v.zeroDropAdjustment
}

// ZeroWindageAdjustment returns the horizontal barrel angle established by zeroing
// (positive tilts the barrel left, matching the trajectory windage sign)
func (v ZeroCalculatedParameters) ZeroWindageAdjustment() unit.Angular {
	return v.zeroWindageAdjustment
}
