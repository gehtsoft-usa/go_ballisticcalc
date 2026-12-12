package externalballistics

import (
	"fmt"
	"math"

	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// TwistRecommendation keeps the rifling twists recommended for a bullet: the slowest twist that
// reaches the minimum stability, the twist of the optimal stability and the fastest useful twist.
type TwistRecommendation struct {
	minimumTwist, optimalTwist, maximumTwist             unit.Distance
	minimumStability, optimalStability, maximumStability float64
}

// MinimumTwist returns the slowest (longest) twist, which reaches the minimum stability
func (v TwistRecommendation) MinimumTwist() unit.Distance { return v.minimumTwist }

// OptimalTwist returns the twist which reaches the optimal stability
func (v TwistRecommendation) OptimalTwist() unit.Distance { return v.optimalTwist }

// MaximumTwist returns the fastest (shortest) twist, which reaches the maximum stability
func (v TwistRecommendation) MaximumTwist() unit.Distance { return v.maximumTwist }

// MinimumStability returns the stability target of the minimum twist
func (v TwistRecommendation) MinimumStability() float64 { return v.minimumStability }

// OptimalStability returns the stability target of the optimal twist
func (v TwistRecommendation) OptimalStability() float64 { return v.optimalStability }

// MaximumStability returns the stability target of the maximum twist
func (v TwistRecommendation) MaximumStability() float64 { return v.maximumStability }

// CalculateStability returns the gyroscopic (Miller) stability factor of the bullet fired from a
// barrel with the rifling twist specified, with Litz's velocity and temperature/pressure corrections
// (the same formula the trajectory calculation uses).
//
// The bullet must have dimensions (diameter and length). When atmosphere is nil, the standard
// conditions are assumed (no temperature/pressure correction).
func CalculateStability(ammunition Ammunition, twist unit.Distance, atmosphere *Atmosphere) (float64, error) {
	if err := validateBulletDimensions(ammunition); err != nil {
		return 0, err
	}
	bullet := ammunition.Bullet()
	diameter := bullet.BulletDiameter().In(unit.DistanceInch)
	t := twist.In(unit.DistanceInch) / diameter
	l := bullet.BulletLength().In(unit.DistanceInch) / diameter
	sd := 30 * bullet.BulletWeight().In(unit.WeightGrain) / (t * t * diameter * diameter * diameter * l * (1 + l*l))
	return sd * twistVelocityFactor(ammunition) * twistPressureTemperatureFactor(atmosphere), nil
}

// RecommendedTwist returns the rifling twist that gives the bullet the stability specified (the
// inverse of CalculateStability). The bullet must have dimensions; the target stability must be
// positive. When atmosphere is nil, the standard conditions are assumed.
func RecommendedTwist(ammunition Ammunition, targetStability float64, atmosphere *Atmosphere) (unit.Distance, error) {
	if err := validateBulletDimensions(ammunition); err != nil {
		return unit.Distance{}, err
	}
	if !(targetStability > 0) {
		return unit.Distance{}, fmt.Errorf("RecommendedTwist: the target stability must be greater than zero")
	}
	bullet := ammunition.Bullet()
	diameter := bullet.BulletDiameter().In(unit.DistanceInch)
	l := bullet.BulletLength().In(unit.DistanceInch) / diameter
	sdNeeded := targetStability / (twistVelocityFactor(ammunition) * twistPressureTemperatureFactor(atmosphere))
	// t is the twist in calibers per turn; the twist step is t * diameter
	t := math.Sqrt(30 * bullet.BulletWeight().In(unit.WeightGrain) / (sdNeeded * diameter * diameter * diameter * l * (1 + l*l)))
	return unit.MustCreateDistance(t*diameter, unit.DistanceInch), nil
}

// RecommendTwist returns the minimum, optimal and maximum twists for the stability targets specified
// (they must satisfy minimum <= optimal <= maximum). When atmosphere is nil, the standard conditions
// are assumed. See RecommendTwistDefault for the commonly used targets.
func RecommendTwist(ammunition Ammunition, atmosphere *Atmosphere, minimumStability, optimalStability, maximumStability float64) (TwistRecommendation, error) {
	if !(minimumStability <= optimalStability && optimalStability <= maximumStability) {
		return TwistRecommendation{}, fmt.Errorf("RecommendTwist: stability targets must satisfy minimum <= optimal <= maximum")
	}
	var r = TwistRecommendation{minimumStability: minimumStability, optimalStability: optimalStability, maximumStability: maximumStability}
	var err error
	if r.minimumTwist, err = RecommendedTwist(ammunition, minimumStability, atmosphere); err != nil {
		return TwistRecommendation{}, err
	}
	if r.optimalTwist, err = RecommendedTwist(ammunition, optimalStability, atmosphere); err != nil {
		return TwistRecommendation{}, err
	}
	if r.maximumTwist, err = RecommendedTwist(ammunition, maximumStability, atmosphere); err != nil {
		return TwistRecommendation{}, err
	}
	return r, nil
}

// RecommendTwistDefault returns the twists for the stability targets 1.5 (minimum, the design value
// of Litz/Berger which reproduces manufacturers' published minimum twists), 2.0 (optimal) and 3.0
// (maximum). When atmosphere is nil, the standard conditions are assumed.
func RecommendTwistDefault(ammunition Ammunition, atmosphere *Atmosphere) (TwistRecommendation, error) {
	return RecommendTwist(ammunition, atmosphere, 1.5, 2.0, 3.0)
}

func twistVelocityFactor(ammunition Ammunition) float64 {
	return math.Pow(ammunition.MuzzleVelocity().In(unit.VelocityFPS)/2800.0, 1.0/3.0)
}

func twistPressureTemperatureFactor(atmosphere *Atmosphere) float64 {
	if atmosphere == nil {
		return 1
	}
	ft := atmosphere.Temperature().In(unit.TemperatureFahrenheit)
	pt := atmosphere.Pressure().In(unit.PressureInHg)
	return ((ft + 460) / (59 + 460)) * (29.92 / pt)
}

func validateBulletDimensions(ammunition Ammunition) error {
	if !ammunition.Bullet().HasDimensions() {
		return fmt.Errorf("the bullet diameter and length are required to compute gyroscopic stability")
	}
	return nil
}
