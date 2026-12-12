package externalballistics

import (
	"math"

	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// MovingTargetLead returns the linear lead for a moving target: how far the target moves across the
// line of sight during the time of flight.
//
// movingDirection is the direction of the target movement relative to the line of sight: 90 degrees
// is a full crossing from the right to the left, 270 degrees from the left to the right, 0 and 180
// degrees are head-on/straight-away (no lead). The sign matches the windage: positive is left.
func MovingTargetLead(targetSpeed unit.Velocity, movingDirection unit.Angular, timeOfFlight Timespan) unit.Distance {
	crossSpeedMps := targetSpeed.In(unit.VelocityMPS) * math.Sin(movingDirection.In(unit.AngularRadian))
	return unit.MustCreateDistance(crossSpeedMps*timeOfFlight.TotalSeconds(), unit.DistanceMeter)
}

// MovingTargetLeadAtPoint returns the linear lead for a moving target at the trajectory point (its
// time of flight). See MovingTargetLead.
func MovingTargetLeadAtPoint(targetSpeed unit.Velocity, movingDirection unit.Angular, point TrajectoryData) unit.Distance {
	return MovingTargetLead(targetSpeed, movingDirection, point.Time())
}

// MovingTargetLeadAngle returns the angular lead for a moving target at the range specified (the
// arctangent of the linear lead over the range). See MovingTargetLead.
func MovingTargetLeadAngle(targetSpeed unit.Velocity, movingDirection unit.Angular, timeOfFlight Timespan, distance unit.Distance) unit.Angular {
	lead := MovingTargetLead(targetSpeed, movingDirection, timeOfFlight).In(unit.DistanceMeter)
	return unit.MustCreateAngular(calculateAdjustment(lead, distance.In(unit.DistanceMeter)), unit.AngularRadian)
}

// MovingTargetLeadAngleAtPoint returns the angular lead for a moving target at the trajectory point
// (its time of flight and distance). See MovingTargetLead.
func MovingTargetLeadAngleAtPoint(targetSpeed unit.Velocity, movingDirection unit.Angular, point TrajectoryData) unit.Angular {
	return MovingTargetLeadAngle(targetSpeed, movingDirection, point.Time(), point.TravelledDistance())
}
