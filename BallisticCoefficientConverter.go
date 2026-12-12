package externalballistics

import (
	"fmt"

	"github.com/gehtsoft-usa/go_ballisticcalc/bmath/unit"
)

// ConvertBallisticCoefficient converts a ballistic coefficient from one standard drag table to
// another (for example G7 to G1) at the reference Mach number specified.
//
// The conversion is table-driven and velocity-aware: the same projectile experiences the same
// physical drag whatever the reference, so at a given Mach number BC_target = BC_source *
// Cd_target(M) / Cd_source(M). Because the curves have different shapes, a converted number is exact
// only at the reference Mach it was computed for. Against manufacturer-published G1/G7 pairs it is
// within about 1 % at supersonic velocities (Mach 1.8 to 2.5) and degrades toward the transonic region.
//
// The source must be a coefficient (not a form factor) and neither table may be GC; the reference
// Mach must be positive.
func ConvertBallisticCoefficient(source BallisticCoefficient, targetTable byte, referenceMach float64) (BallisticCoefficient, error) {
	if source.ValueType() != BC {
		return BallisticCoefficient{}, fmt.Errorf("ConvertBallisticCoefficient: only a coefficient (not a form factor) can be converted between tables")
	}
	if source.Table() == DragTableGC || targetTable == DragTableGC {
		return BallisticCoefficient{}, fmt.Errorf("ConvertBallisticCoefficient: conversion requires standard drag tables on both sides; the custom GC table has no fixed curve")
	}
	if !(referenceMach > 0) {
		return BallisticCoefficient{}, fmt.Errorf("ConvertBallisticCoefficient: the reference Mach number must be greater than zero")
	}
	if source.Table() == targetTable {
		return source, nil
	}
	sourceData, sourceCurve, err := standardDragCurve(source.Table())
	if err != nil {
		return BallisticCoefficient{}, err
	}
	targetData, targetCurve, err := standardDragCurve(targetTable)
	if err != nil {
		return BallisticCoefficient{}, err
	}
	cdSource := calculateByCurveNearest(sourceData, sourceCurve, referenceMach)
	cdTarget := calculateByCurveNearest(targetData, targetCurve, referenceMach)
	return CreateBallisticCoefficient(source.Value()*cdTarget/cdSource, targetTable)
}

// ConvertBallisticCoefficientAtVelocity converts a ballistic coefficient to another standard drag
// table at the reference velocity specified, representative of the intended range band. The speed of
// sound of the atmosphere sets the Mach number. See ConvertBallisticCoefficient.
func ConvertBallisticCoefficientAtVelocity(source BallisticCoefficient, targetTable byte, referenceVelocity unit.Velocity, atmosphere Atmosphere) (BallisticCoefficient, error) {
	if !(referenceVelocity.In(unit.VelocityFPS) > 0) {
		return BallisticCoefficient{}, fmt.Errorf("ConvertBallisticCoefficientAtVelocity: the reference velocity must be greater than zero")
	}
	mach := referenceVelocity.In(unit.VelocityMPS) / atmosphere.Mach().In(unit.VelocityMPS)
	return ConvertBallisticCoefficient(source, targetTable, mach)
}
