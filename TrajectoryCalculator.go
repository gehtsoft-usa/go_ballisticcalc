package externalballistics

import (
	"fmt"
	"math"

	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/vector"
)

const cMinimumVelocity float64 = 50.0
const cMaximumDrop float64 = -15000
const cGravityConstant float64 = 32.17405
const cCoriolisOmega float64 = 7.2921159e-5 // Earth rotation rate, rad/s (§1.7)

// cRangeEmitEpsilon is the line-of-sight tolerance (ft) for emitting an output row: a step is
// shortened to land on the requested range, and this lets the row emit when it lands a hair short
// (velocity decay within the shortened step). 1 mm, as in the .NET engine.
const cRangeEmitEpsilon float64 = 1e-3 / 0.3048

// cZeroImpactTolerance is how close (ft) an output row must be to the zero distance to be taken as
// the impact point by the zeroing solve (0.05 m, as in the .NET engine).
const cZeroImpactTolerance float64 = 0.05 / 0.3048

// cZeroMaxApproximations is the maximum number of Newton iterations of the zeroing solve
const cZeroMaxApproximations int = 100

// cDefaultZeroAccuracy is the default accuracy of the zeroing solve, in millimeters
const cDefaultZeroAccuracy float64 = 0.1

// IntegratorMidpointRK2 selects the midpoint (second-order Runge-Kutta) integration scheme: two drag
// evaluations per step, which supports a coarser step at equal accuracy. It is the default.
const IntegratorMidpointRK2 byte = 1

// IntegratorEuler selects the semi-implicit (symplectic) Euler integration scheme, the original one.
// Lower the maximum calculation step size (e.g. to 0.1 m) when using it.
const IntegratorEuler byte = 2

// TrajectoryCalculator table is used to calculate the trajectory of a projectile shot with the parameters specified
//
// A calculator is safe for concurrent use as long as its configuration (maximum step size and the
// integrator) is not changed while calculations are running: the calculation methods keep no state
// on the calculator.
type TrajectoryCalculator struct {
	maximumCalculatorStepSize unit.Distance
	integrator                byte
}

// MaximumCalculatorStepSize returns the maximum size of one calculation iteration.
func (v TrajectoryCalculator) MaximumCalculatorStepSize() unit.Distance {
	return v.maximumCalculatorStepSize
}

// SetMaximumCalculatorStepSize sets the maximum size of one calculation iteration.
//
// The default value is 1 m, which paired with the default midpoint integrator runs about ten times
// coarser than the historical 10 cm Euler step at equal accuracy. Lower it (e.g. to 0.1 m) if you
// switch to the Euler integrator.
func (v *TrajectoryCalculator) SetMaximumCalculatorStepSize(x unit.Distance) {
	v.maximumCalculatorStepSize = x
}

// Integrator returns the integration scheme (IntegratorMidpointRK2 or IntegratorEuler)
func (v TrajectoryCalculator) Integrator() byte {
	return v.integrator
}

// SetIntegrator sets the integration scheme (IntegratorMidpointRK2 or IntegratorEuler).
// It is used by the trajectory calculation and by the zeroing solve that drives it.
func (v *TrajectoryCalculator) SetIntegrator(integrator byte) {
	v.integrator = integrator
}

// getCalculationStep returns the integration step (in feet) for the output step specified.
//
// The step is floored by orders of magnitude in the unit of the output step (as the .NET engine
// does), so the derived step does not depend on the internal unit of the calculation.
func (v TrajectoryCalculator) getCalculationStep(step unit.Distance) float64 {
	var units = step.Units()
	var value = step.In(units) / 2 //do it twice for increased accuracy of velocity calculation and 10 times per step
	var maximumStep = v.maximumCalculatorStepSize.In(units)

	if value > maximumStep {
		var stepOrder = int(math.Floor(math.Log10(value)))
		var maximumOrder = int(math.Floor(math.Log10(maximumStep)))

		value = value / math.Pow(10, float64(stepOrder-maximumOrder+1))
	}
	return unit.MustCreateDistance(value, units).In(unit.DistanceFoot)
}

// CreateTrajectoryCalculator creates and instance of the trajectory calculator
//
// The calculator uses the midpoint (RK2) integrator with a maximum step of 1 m, as the .NET engine does.
func CreateTrajectoryCalculator() TrajectoryCalculator {
	return TrajectoryCalculator{
		maximumCalculatorStepSize: unit.MustCreateDistance(1, unit.DistanceMeter),
		integrator:                IntegratorMidpointRK2,
	}
}

// ZeroingOptions keeps the optional parameters of the zeroing calculation
type ZeroingOptions struct {
	// Shot is the optional shot; only its shot angle, azimuth and latitude are used
	Shot *ShotParameters
	// Wind is the optional wind at zeroing; when it is empty, zeroing is done in calm air
	Wind []WindInfo
	// Accuracy is the accuracy of the solve; when it is zero, 0.1 mm is used
	Accuracy unit.Distance
}

// SightAngle calculates the sight angle for a rifle with scope height specified and zeroed using the ammo specified at
// the range specified and under the conditions (atmosphere) specified.
//
// The calculated value is to be used as sightAngle parameter of the ShotParameters structure.
//
// Deprecated: use CalculateZeroParameters, which also returns the horizontal (windage) adjustment and
// reports an unreachable zero as an error. SightAngle returns a zero angle when the zero cannot be found.
func (v TrajectoryCalculator) SightAngle(ammunition Ammunition, weapon Weapon, atmosphere Atmosphere) unit.Angular {
	zero, err := v.CalculateZeroParameters(ammunition, weapon, atmosphere)
	if err != nil {
		return unit.MustCreateAngular(0, unit.AngularRadian)
	}
	return zero.ZeroDropAdjustment()
}

// CalculateZeroParameters calculates the vertical and horizontal barrel adjustments that zero the
// weapon at the zero distance, in calm air.
//
// The ammunition and the atmosphere are overridden by the ones of the weapon's zero info when set.
// See CalculateZeroParametersWithOptions for the details.
func (v TrajectoryCalculator) CalculateZeroParameters(ammunition Ammunition, weapon Weapon, atmosphere Atmosphere) (ZeroCalculatedParameters, error) {
	return v.CalculateZeroParametersWithOptions(ammunition, weapon, atmosphere, ZeroingOptions{})
}

// CalculateZeroParametersWithOptions calculates the vertical and horizontal barrel adjustments that
// zero the weapon at the zero distance.
//
// The impact is placed on the aim point, offset by the zero info's vertical and horizontal offsets.
// The solve drives the full trajectory calculation, so spin drift, Coriolis and aerodynamic jump are
// all accounted for in the zero. Wind is optional: pass it to zero under a known condition, or leave
// it empty to zero in calm air. The optional shot contributes only its shot angle, azimuth and latitude.
//
// The ammunition and the atmosphere are overridden by the ones of the weapon's zero info when set.
//
// A *ZeroRangeCantBeReachedError is returned when the projectile cannot reach the zero distance or
// the solve does not converge.
func (v TrajectoryCalculator) CalculateZeroParametersWithOptions(ammunition Ammunition, weapon Weapon, atmosphere Atmosphere, options ZeroingOptions) (ZeroCalculatedParameters, error) {
	var zero = weapon.Zero()
	if zero.HasAmmunition() {
		ammunition = zero.Ammunition()
	}
	if zero.HasAtmosphere() {
		atmosphere = zero.Atmosphere()
	}

	var accuracyMillimeters = options.Accuracy.In(unit.DistanceMillimeter)
	if accuracyMillimeters <= 0 {
		accuracyMillimeters = cDefaultZeroAccuracy
	}

	var verticalTarget = zero.VerticalOffset().In(unit.DistanceFoot)
	var horizontalTarget = zero.HorizontalOffset().In(unit.DistanceFoot)
	var zeroDistance = zero.ZeroDistance().In(unit.DistanceFoot)

	// A single output row exactly at the zero distance (the range clamp lands it there).
	var solveShot = ShotParameters{
		sightAngle:      unit.MustCreateAngular(0, unit.AngularRadian),
		shotAngle:       unit.MustCreateAngular(0, unit.AngularRadian),
		cantAngle:       unit.MustCreateAngular(0, unit.AngularRadian),
		maximumDistance: zero.ZeroDistance(),
		step:            zero.ZeroDistance(),
	}
	if options.Shot != nil {
		solveShot.shotAngle = options.Shot.shotAngle
		solveShot.azimuth = options.Shot.azimuth
		solveShot.latitude = options.Shot.latitude
		solveShot.hasLatitude = options.Shot.hasLatitude
	}

	var dropAdjustment, windageAdjustment float64 // radians

	for approximation := 0; approximation < cZeroMaxApproximations; approximation++ {
		solveShot.sightAngle = unit.MustCreateAngular(dropAdjustment, unit.AngularRadian)
		solveShot.zeroWindageAdjustment = unit.MustCreateAngular(windageAdjustment, unit.AngularRadian)

		trajectory, err := v.Calculate(ammunition, weapon, atmosphere, solveShot, options.Wind)
		if err != nil {
			if _, ok := err.(*TrajectoryCannotBeCalculatedError); ok {
				// The correction has walked the barrel elevation past the vertical, so the launch no
				// longer sends the projectile downrange. For an unreachable zero this happens before
				// the projectile falls out of the table, and it is still the zero distance at fault.
				return ZeroCalculatedParameters{}, &ZeroRangeCantBeReachedError{
					Message: "the barrel elevation required to reach the zero distance no longer sends the projectile downrange",
					Cause:   err,
				}
			}
			return ZeroCalculatedParameters{}, err
		}

		var impact *TrajectoryData
		for k := len(trajectory) - 1; k >= 0; k-- {
			if math.Abs(trajectory[k].TravelledDistance().In(unit.DistanceFoot)-zeroDistance) < cZeroImpactTolerance {
				impact = &trajectory[k]
				break
			}
		}
		if impact == nil {
			return ZeroCalculatedParameters{}, &ZeroRangeCantBeReachedError{Message: "the projectile cannot reach the zero distance"}
		}

		// Miss at the zero distance: +vertical => impact below the target => raise; +horizontal =>
		// impact right of the target (windage is left +) => tilt left. Newton step: the linear miss
		// over the zero distance is (to the first order) the exact angular correction.
		var verticalMiss = verticalTarget - impact.Drop().In(unit.DistanceFoot)
		var horizontalMiss = horizontalTarget - impact.Windage().In(unit.DistanceFoot)

		var verticalOk = math.Abs(verticalMiss)*304.8 < accuracyMillimeters
		var horizontalOk = math.Abs(horizontalMiss)*304.8 < accuracyMillimeters
		if verticalOk && horizontalOk {
			return CreateZeroCalculatedParameters(
				unit.MustCreateAngular(dropAdjustment, unit.AngularRadian),
				unit.MustCreateAngular(windageAdjustment, unit.AngularRadian)), nil
		}

		if !verticalOk {
			dropAdjustment += calculateAdjustment(verticalMiss, zeroDistance)
		}
		if !horizontalOk {
			windageAdjustment += calculateAdjustment(horizontalMiss, zeroDistance)
		}
	}

	return ZeroCalculatedParameters{}, &ZeroRangeCantBeReachedError{Message: "the projectile cannot be zeroed at the specified distance"}
}

// Trajectory calculates the trajectory with the parameters specified
//
// It is Calculate without the error: when the trajectory cannot be calculated the points calculated
// so far are returned (or nil when the ballistic coefficient is unusable).
func (v TrajectoryCalculator) Trajectory(ammunition Ammunition, weapon Weapon, atmosphere Atmosphere, shotInfo ShotParameters, windInfo []WindInfo) []TrajectoryData {
	ranges, _ := v.Calculate(ammunition, weapon, atmosphere, shotInfo, windInfo)
	return ranges
}

// Calculate calculates the trajectory with the parameters specified
//
// The result has one point per output step, from the muzzle to the maximum distance. When the
// trajectory ends early (the projectile is too slow or dropped too far) the remaining points are
// left zero-valued.
//
// An error is returned when the ballistic coefficient is not a positive finite number, and a
// *TrajectoryCannotBeCalculatedError when the parameters cannot be integrated (an integration step
// does not move the projectile downrange, or the velocity is no longer a finite number); in the
// latter case the points calculated so far are returned along with the error.
//
//nolint:gocognit,gocyclo // the integration loop is kept in one function on purpose (hot path), as in .NET
func (v TrajectoryCalculator) Calculate(ammunition Ammunition, weapon Weapon, atmosphere Atmosphere, shotInfo ShotParameters, windInfo []WindInfo) ([]TrajectoryData, error) {
	var bullet = ammunition.Bullet()

	// The whole drag term is divided by the ballistic coefficient, so a zero or negative one makes
	// the drag infinite or negative and the integration meaningless.
	var ballisticCoefficient = bullet.GetBallisticCoefficient()
	if math.IsNaN(ballisticCoefficient) || math.IsInf(ballisticCoefficient, 0) || ballisticCoefficient <= 0 {
		return nil, fmt.Errorf("TrajectoryCalculator: the ballistic coefficient must be a positive finite number")
	}
	var ballisticFactor = 1 / ballisticCoefficient
	var ballisticCoefficientInfo = bullet.BallisticCoefficient()

	var rangeTo = shotInfo.MaximumDistance().In(unit.DistanceFoot)
	var step = shotInfo.Step().In(unit.DistanceFoot)
	var calculationStep = v.getCalculationStep(shotInfo.Step())

	var bulletWeight = bullet.BulletWeight().In(unit.WeightGrain)
	var stabilityCoefficient = 1.0
	var calculateDrift bool

	if weapon.HasTwist() && bullet.HasDimensions() {
		stabilityCoefficient = calculateStabilityCoefficient(ammunition, weapon, atmosphere)
		calculateDrift = true
	}

	var rangesLength = int(math.Floor(rangeTo/step)) + 1
	var ranges = make([]TrajectoryData, rangesLength)

	// Vertical: zero elevation + per-shot elevation clicks + line-of-sight incline.
	var barrelElevation = shotInfo.ZeroDropAdjustment().In(unit.AngularRadian) +
		shotInfo.ShotDropAdjustment().In(unit.AngularRadian)
	var lineOfSight = shotInfo.ShotAngle().In(unit.AngularRadian)
	var hasShotAngle = lineOfSight != 0
	barrelElevation += lineOfSight

	// Horizontal: zero windage + per-shot windage clicks. Positive tilts the barrel left (seeds +vz),
	// producing positive (left) windage, so a +N windage adjustment cancels a -N (right) drift.
	var windageAngle = shotInfo.ZeroWindageAdjustment().In(unit.AngularRadian) +
		shotInfo.ShotWindageAdjustment().In(unit.AngularRadian)

	var lineOfSightTan = math.Tan(lineOfSight)
	var lineOfDepartureTan = math.Tan(barrelElevation)
	var lineOfSightCos = math.Cos(lineOfSight)
	var lineOfSightSin = math.Sin(lineOfSight)

	var sightHeight = weapon.SightHeight().In(unit.DistanceFoot)
	var muzzleVelocity = ammunition.MuzzleVelocity().In(unit.VelocityFPS)

	// Velocity (fps): x - towards the target, y - vertical, z - lateral. The azimuth does not tilt
	// the muzzle vector, it is a pure scalar of the Coriolis terms.
	var vx = muzzleVelocity * math.Cos(barrelElevation) * math.Cos(windageAngle)
	var vy = muzzleVelocity * math.Sin(barrelElevation)
	var vz = muzzleVelocity * math.Cos(barrelElevation) * math.Sin(windageAngle)

	// Position (ft): x - towards the target, y - drop, z - windage
	var rx, ry, rz = 0.0, -sightHeight, 0.0

	var currentWind int
	var nextWindRange = 1e7
	var windVector = vector.Create(0, 0, 0)
	if len(windInfo) >= 1 {
		if len(windInfo) > 1 {
			nextWindRange = windInfo[0].untilDistance.In(unit.DistanceFoot)
		}
		windVector = windToVector(shotInfo, windInfo[0])
	}

	var twistCoefficient float64
	if calculateDrift {
		if weapon.Twist().Direction() == TwistLeft {
			twistCoefficient = 1
		} else {
			twistCoefficient = -1
		}
	}

	// §1.7 Coriolis / Eötvös: closed-form per-output-point corrections (Earth rotation), applied only
	// when a latitude is provided. Time-of-flight, velocity and range are untouched. Azimuth is a pure
	// scalar here (0° = North, clockwise → 90° = East); it does not tilt the muzzle vector.
	var coriolis = shotInfo.HasLatitude()
	var coriolisHCoef float64
	var coriolisVRatio = 1.0
	if coriolis {
		var sinLat = math.Sin(shotInfo.Latitude().In(unit.AngularRadian))
		var cosLat = math.Cos(shotInfo.Latitude().In(unit.AngularRadian))
		var azSin = math.Sin(shotInfo.Azimuth().In(unit.AngularRadian))
		// Horizontal (windage) coefficient, azimuth-independent (sign carried by sin(latitude)).
		coriolisHCoef = cCoriolisOmega * sinLat
		// Vertical Eötvös as a gravity ratio g_eff/g (dimensionless). muzzleVelocity is fps and
		// cGravityConstant is ft/s², so muzzleVelocity/cGravityConstant is seconds — units cancel.
		coriolisVRatio = 1.0 - 2.0*cCoriolisOmega*cosLat*azSin*muzzleVelocity/cGravityConstant
	}

	// Aerodynamic (crosswind) jump — Litz, Applied Ballistics Eq 5.4. A horizontal crosswind gives a
	// spin-stabilized bullet a vertical deflection imparted at the muzzle, then constant in angle:
	//   Y[MOA per mph] = 0.01*Sg - 0.0024*L_calibers + 0.032
	// Gated exactly like spin drift. Up for a wind from the right with a right-hand twist (the sign
	// flips for a left twist or a wind from the left). The jump is imparted at the muzzle, so only the
	// first wind zone is used.
	var aeroJumpAngle float64 // radians
	if calculateDrift && len(windInfo) >= 1 {
		var lengthCalibers = bullet.BulletLength().In(unit.DistanceInch) / bullet.BulletDiameter().In(unit.DistanceInch)
		var aeroJumpMoaPerMph = 0.01*stabilityCoefficient - 0.0024*lengthCalibers + 0.032
		var crossFromRightMph = windInfo[0].velocity.In(unit.VelocityMPH) * math.Sin(windInfo[0].direction.In(unit.AngularRadian))
		var verticalJumpSign = 1.0
		if weapon.Twist().Direction() == TwistLeft {
			verticalJumpSign = -1.0
		}
		aeroJumpAngle = unit.MustCreateAngular(aeroJumpMoaPerMph*crossFromRightMph*verticalJumpSign, unit.AngularMOA).In(unit.AngularRadian)
	}

	// Cache atmosphere calculations - only update when altitude changes by > 1 meter
	const altDelta = 3.28084 // 1 meter in feet
	var alt = atmosphere.Altitude().In(unit.DistanceFoot)
	var densityFactor, mach = atmosphere.getDensityFactorAndMachForAltitude(alt)
	var lastAtAltitude = alt

	var currentItem int
	var nextRangeDistance = 0.0
	var distance = 0.0 // slant distance along line of sight
	var time = 0.0
	var velocity = math.Sqrt(vx*vx + vy*vy + vz*vz)

	// §1.3: `distance` is the line-of-sight (slant) distance rx/cos(losAngle), so the one-step end
	// margin must be in the same frame or steep shots stop one output step early.
	var maximumRange = rangeTo + calculationStep/lineOfSightCos

	for distance <= maximumRange {
		// Update density and mach only when altitude changes by more than altDelta
		if math.Abs(lastAtAltitude-alt) > altDelta {
			densityFactor, mach = atmosphere.getDensityFactorAndMachForAltitude(alt)
			lastAtAltitude = alt
		}

		// A non-finite velocity means the integration has blown up rather than reached a physical
		// limit; the limits below compare false against NaN and would let it through.
		if math.IsNaN(velocity) || math.IsInf(velocity, 0) {
			return ranges, &TrajectoryCannotBeCalculatedError{
				Message: "the projectile velocity is not a finite number - check the ballistic coefficient and the drag table",
			}
		}

		// The minimum velocity is also tested on vx: the step is derived from vx, so a projectile
		// whose horizontal velocity has decayed would keep the loop alive with an ever growing dt.
		if vx < cMinimumVelocity || velocity < cMinimumVelocity || ry < cMaximumDrop {
			break
		}

		if rx >= nextWindRange {
			currentWind++
			windVector = windToVector(shotInfo, windInfo[currentWind])

			if currentWind == len(windInfo)-1 {
				nextWindRange = 1e7
			} else {
				nextWindRange = windInfo[currentWind].untilDistance.In(unit.DistanceFoot)
			}
		}

		if distance >= nextRangeDistance-cRangeEmitEpsilon {
			var windage = rz
			if calculateDrift {
				// §1.5: spin drift is horizontal; on an inclined shot only its cos-projection lies
				// in the reported windage plane, hence the * lineOfSightCos factor.
				windage += (1.25 * (stabilityCoefficient + 1.2) * math.Pow(time, 1.83) * twistCoefficient) / 12.0 * lineOfSightCos
			}

			// Calculate line of sight and line of departure elevations
			var lineOfSightElevation = rx * lineOfSightTan
			var lineOfDepartureElevation = rx*lineOfDepartureTan - sightHeight

			// §1.7 Coriolis / Eötvös. Horizontal deflects right in the N hemisphere; our windage is
			// left +/right − so subtract. Eötvös modifies gravity, which acts only on the gravitational
			// fall below the vacuum bore line (== lineOfDepartureElevation), so scale that fall by
			// g_eff/g and rebuild; the bore line (hence the exact −sightHeight muzzle drop where the
			// fall is 0) is left untouched. The integrator state (ry) is never mutated.
			var ryEffective = ry
			if coriolis {
				windage -= coriolisHCoef * distance * time
				var boreLine = lineOfDepartureElevation
				ryEffective = boreLine + (ry-boreLine)*coriolisVRatio
			}

			// Calculate drop and adjustments
			var drop = ryEffective
			var dropFlat = ryEffective

			// If shot angle is present, rotate coordinates to account for incline/decline.
			// §1.6 (intentional quirk — do NOT "simplify"): sightHeight is added in the vertical
			// frame but subtracted back in the rotated frame; the residual sightHeight*(cos-1)
			// deliberately pins the muzzle drop to exactly -sightHeight while every downrange point
			// uses the true perpendicular rotation.
			if hasShotAngle {
				var y = ryEffective + sightHeight
				var yRotated = -rx*lineOfSightSin + y*lineOfSightCos
				drop = yRotated - sightHeight
			}

			// Aerodynamic jump: a constant angle => a vertical offset linear in range (positive = up).
			if aeroJumpAngle != 0 {
				drop += aeroJumpAngle * distance
				dropFlat += aeroJumpAngle * rx
			}

			var dropAdjustment, windageAdjustment float64
			if hasShotAngle {
				dropAdjustment = getCorrection(distance, drop)
				windageAdjustment = getCorrection(distance, windage)
			} else {
				dropAdjustment = getCorrection(rx, drop)
				windageAdjustment = getCorrection(rx, windage)
			}

			var point = TrajectoryData{
				time:                     Timespan{time: time},
				travelDistance:           unit.MustCreateDistance(distance, unit.DistanceFoot),
				travelDistanceFlat:       unit.MustCreateDistance(rx, unit.DistanceFoot),
				drop:                     unit.MustCreateDistance(drop, unit.DistanceFoot),
				dropFlat:                 unit.MustCreateDistance(dropFlat, unit.DistanceFoot),
				dropAdjustment:           unit.MustCreateAngular(dropAdjustment, unit.AngularRadian),
				lineOfSightElevation:     unit.MustCreateDistance(lineOfSightElevation, unit.DistanceFoot),
				lineOfDepartureElevation: unit.MustCreateDistance(lineOfDepartureElevation, unit.DistanceFoot),
				windage:                  unit.MustCreateDistance(windage, unit.DistanceFoot),
				windageAdjustment:        unit.MustCreateAngular(windageAdjustment, unit.AngularRadian),
				velocity:                 unit.MustCreateVelocity(velocity, unit.VelocityFPS),
				mach:                     velocity / mach,
				energy:                   unit.MustCreateEnergy(calculateEnergy(bulletWeight, velocity), unit.EnergyFootPound),
				optimalGameWeight:        unit.MustCreateWeight(calculateOgv(bulletWeight, velocity), unit.WeightPound),
			}
			if calculateDrift {
				// Downrange gyroscopic stability: Sg grows as (v0/v)^1.25 because spin decays more
				// slowly than velocity.
				point.gyroscopicStability = stabilityCoefficient * math.Pow(muzzleVelocity/velocity, 1.25)
				point.hasGyroscopicStability = true
			}
			ranges[currentItem] = point

			nextRangeDistance += step
			currentItem++
			if currentItem == len(ranges) {
				break
			}
		}

		// --- Physics integration step ---

		// Shorten only the sub-step that would cross the next output range so the row is emitted
		// (near-)exactly at the requested distance rather than up to one coarse step past it.
		var effectiveStep = calculationStep
		var stepToNextRange = (nextRangeDistance - distance) * lineOfSightCos
		if stepToNextRange > 0 && stepToNextRange < effectiveStep {
			effectiveStep = stepToNextRange
		}

		// Derived from the current vx so the along-bore advance per step is ~effectiveStep for both
		// integrators.
		var deltaTime = effectiveStep / vx
		var rxBefore = rx
		var dry float64

		if v.integrator == IntegratorEuler {
			// Semi-implicit (symplectic) Euler — the position uses the just-updated velocity.
			var ax, ay, az = acceleration(vx, vy, vz, windVector, ballisticFactor, densityFactor, mach, ballisticCoefficientInfo)
			vx += ax * deltaTime
			vy += ay * deltaTime
			vz += az * deltaTime

			rx += vx * deltaTime
			dry = vy * deltaTime
			rz += vz * deltaTime
		} else {
			// Midpoint (second-order Runge-Kutta): evaluate the acceleration at the start, step the
			// velocity a half-dt to the midpoint, re-evaluate, then advance the velocity by the
			// midpoint acceleration and the position by the midpoint velocity. Density and Mach are
			// held at the loop-top altitude.
			var a1x, a1y, a1z = acceleration(vx, vy, vz, windVector, ballisticFactor, densityFactor, mach, ballisticCoefficientInfo)
			var half = deltaTime * 0.5
			var vmx = vx + a1x*half
			var vmy = vy + a1y*half
			var vmz = vz + a1z*half

			var a2x, a2y, a2z = acceleration(vmx, vmy, vmz, windVector, ballisticFactor, densityFactor, mach, ballisticCoefficientInfo)
			vx += a2x * deltaTime
			vy += a2y * deltaTime
			vz += a2z * deltaTime

			rx += vmx * deltaTime
			dry = vmy * deltaTime
			rz += vmz * deltaTime
		}
		ry += dry

		// The loop can only end by advancing downrange: every termination condition is reached
		// through rx. A step which leaves rx where it was, or moves it backwards, would spin forever.
		if !(rx > rxBefore) {
			return ranges, &TrajectoryCannotBeCalculatedError{}
		}

		distance = rx / lineOfSightCos // slant distance
		alt += dry
		velocity = math.Sqrt(vx*vx + vy*vy + vz*vz)
		// §1.4: reported flight time is the sum of the integration timesteps.
		time += deltaTime
	}
	return ranges, nil
}

// acceleration returns the drag + gravity acceleration (ft/s²) at the velocity (fps) specified
func acceleration(vx, vy, vz float64, wind vector.Vector, ballisticFactor, densityFactor, mach float64, bc BallisticCoefficient) (float64, float64, float64) {
	var vax = vx - wind.X
	var vay = vy - wind.Y
	var vaz = vz - wind.Z
	var velocityAdjusted = math.Sqrt(vax*vax + vay*vay + vaz*vaz)
	var drag = ballisticFactor * densityFactor * velocityAdjusted * bc.Drag(velocityAdjusted/mach)
	return -drag * vax, -drag*vay - cGravityConstant, -drag * vaz
}

func calculateStabilityCoefficient(ammunitionInfo Ammunition, rifleInfo Weapon, atmosphere Atmosphere) float64 {
	var weight = ammunitionInfo.Bullet().BulletWeight().In(unit.WeightGrain)
	var diameter = ammunitionInfo.Bullet().BulletDiameter().In(unit.DistanceInch)
	var twist = rifleInfo.Twist().Twist().In(unit.DistanceInch) / diameter
	var length = ammunitionInfo.Bullet().BulletLength().In(unit.DistanceInch) / diameter
	var sd = 30 * weight / (math.Pow(twist, 2) * math.Pow(diameter, 3) * length * (1 + math.Pow(length, 2)))
	var fv = math.Pow(ammunitionInfo.MuzzleVelocity().In(unit.VelocityFPS)/2800, 1.0/3.0)

	var ft = atmosphere.Temperature().In(unit.TemperatureFahrenheit)
	var pt = atmosphere.Pressure().In(unit.PressureInHg)
	var ftp = ((ft + 460) / (59 + 460)) * (29.92 / pt)

	return sd * fv * ftp
}

func windToVector(shot ShotParameters, wind WindInfo) vector.Vector {
	var shotAngle = shot.ZeroDropAdjustment().In(unit.AngularRadian) +
		shot.ShotDropAdjustment().In(unit.AngularRadian) +
		shot.ShotAngle().In(unit.AngularRadian)
	var sightCosine = math.Cos(shotAngle)
	var sightSine = math.Sin(shotAngle)
	var cantCosine = math.Cos(shot.CantAngle().In(unit.AngularRadian))
	var cantSine = math.Sin(shot.CantAngle().In(unit.AngularRadian))
	var rangeVelocity = wind.velocity.In(unit.VelocityFPS) * math.Cos(wind.direction.In(unit.AngularRadian))
	var crossComponent = wind.velocity.In(unit.VelocityFPS) * math.Sin(wind.direction.In(unit.AngularRadian))
	var rangeFactor = -rangeVelocity * sightSine
	return vector.Create(rangeVelocity*sightCosine, rangeFactor*cantCosine+crossComponent*cantSine, crossComponent*cantCosine-rangeFactor*cantSine)
}

func getCorrection(distance, offset float64) float64 {
	return math.Atan(offset / distance)
}

// calculateAdjustment returns the angle (radians) that moves the impact by the offset at the distance
func calculateAdjustment(offset, distance float64) float64 {
	if distance > 0 {
		return math.Atan(offset / distance)
	}
	return 0
}

func calculateEnergy(bulletWeight, velocity float64) float64 {
	return bulletWeight * math.Pow(velocity, 2) / 450400
}

func calculateOgv(bulletWeight, velocity float64) float64 {
	return math.Pow(bulletWeight, 2) * math.Pow(velocity, 3) * 1.5e-12
}
