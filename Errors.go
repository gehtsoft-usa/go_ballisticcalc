package externalballistics

// TrajectoryCannotBeCalculatedError is returned when the parameters of a shot cannot be integrated:
// an integration step does not move the projectile downrange, or the projectile velocity is no longer
// a finite number (e.g. because of an unusable drag table).
type TrajectoryCannotBeCalculatedError struct {
	Message string
}

func (e *TrajectoryCannotBeCalculatedError) Error() string {
	if e.Message == "" {
		return "the trajectory cannot be calculated with the parameters specified"
	}
	return e.Message
}

// ZeroRangeCantBeReachedError is returned by the zeroing calculation when the projectile cannot reach
// the zero distance or the zeroing solve does not converge.
type ZeroRangeCantBeReachedError struct {
	Message string
	Cause   error
}

func (e *ZeroRangeCantBeReachedError) Error() string {
	if e.Cause != nil {
		return e.Message + ": " + e.Cause.Error()
	}
	return e.Message
}

// Unwrap returns the underlying error, if any
func (e *ZeroRangeCantBeReachedError) Unwrap() error {
	return e.Cause
}
