package profile

import "testing"

func TestScheduledHibernationUsesHibernationProfile(t *testing.T) {
	for _, state := range []string{"hibernating-for-imminent", "hibernating-for"} {
		if got := Derive("armed", state); got != ArmedHibernation {
			t.Errorf("Derive(armed, %s) = %v, want %v", state, got, ArmedHibernation)
		}
	}
	if got := Derive("armed", "running"); got != ArmedAwake {
		t.Errorf("Derive(armed, running) = %v, want %v", got, ArmedAwake)
	}
}
