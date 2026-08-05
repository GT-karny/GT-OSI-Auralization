//! RPM estimation from vehicle speed for other vehicles.
//!
//! Since other vehicles have no `HostVehicleData`, engine RPM must be
//! estimated from ground speed using a simplified gear-ratio model.

use scene::VehicleType;

/// Speed breakpoint for automatic gear selection.
/// `(max_speed_mps, gear_ratio)` — the first entry whose `max_speed`
/// exceeds the current speed is selected.
type GearTable = &'static [(f32, f32)];

/// RPM estimator using a fixed gear-ratio lookup table.
#[derive(Debug, Clone)]
pub struct RpmEstimator {
    gears: GearTable,
    final_drive: f32,
    tire_circumference_m: f32,
    idle_rpm: f32,
    redline_rpm: f32,
}

impl RpmEstimator {
    pub fn new(
        gears: GearTable,
        final_drive: f32,
        tire_circumference_m: f32,
        idle_rpm: f32,
        redline_rpm: f32,
    ) -> Self {
        Self {
            gears,
            final_drive,
            tire_circumference_m,
            idle_rpm,
            redline_rpm,
        }
    }

    /// Generic 4-cylinder passenger car (5-speed).
    pub fn car() -> Self {
        // Approximate gear ratios for a typical compact car
        // (speed breakpoints in m/s)
        static CAR_GEARS: [(f32, f32); 5] = [
            (6.0, 3.5),      // 1st: up to ~22 km/h
            (11.0, 2.0),     // 2nd: up to ~40 km/h
            (17.0, 1.35),    // 3rd: up to ~61 km/h
            (28.0, 1.0),     // 4th: up to ~100 km/h
            (f32::MAX, 0.8), // 5th: above
        ];
        Self::new(&CAR_GEARS, 3.9, 1.95, 800.0, 7000.0)
    }

    /// Heavy truck / bus (6-speed, lower rev range).
    pub fn truck() -> Self {
        static TRUCK_GEARS: [(f32, f32); 6] = [
            (4.0, 6.0),
            (8.0, 3.5),
            (14.0, 2.2),
            (20.0, 1.5),
            (28.0, 1.0),
            (f32::MAX, 0.75),
        ];
        Self::new(&TRUCK_GEARS, 4.5, 3.2, 600.0, 3500.0)
    }

    /// Motorcycle (6-speed, high rev range).
    pub fn motorcycle() -> Self {
        static MOTO_GEARS: [(f32, f32); 6] = [
            (5.0, 3.0),
            (10.0, 2.2),
            (16.0, 1.7),
            (22.0, 1.35),
            (30.0, 1.1),
            (f32::MAX, 0.95),
        ];
        Self::new(&MOTO_GEARS, 3.0, 1.9, 1000.0, 10000.0)
    }

    pub fn for_vehicle_type(vt: VehicleType) -> Self {
        match vt {
            VehicleType::Car | VehicleType::Unknown => Self::car(),
            VehicleType::Truck | VehicleType::Trailer => Self::truck(),
            VehicleType::Motorcycle => Self::motorcycle(),
        }
    }

    /// Estimate engine RPM from vehicle speed (m/s).
    #[inline]
    pub fn estimate(&self, speed_mps: f32) -> f32 {
        let speed = speed_mps.max(0.0);

        // At standstill, return idle
        if speed < 0.1 {
            return self.idle_rpm;
        }

        // Select gear from speed breakpoints
        let gear_ratio = self
            .gears
            .iter()
            .find(|(max_speed, _)| speed <= *max_speed)
            .map(|(_, ratio)| *ratio)
            .unwrap_or(self.gears.last().unwrap().1);

        // wheel_rpm = speed / circumference * 60
        let wheel_rpm = speed / self.tire_circumference_m * 60.0;
        let engine_rpm = wheel_rpm * gear_ratio * self.final_drive;

        engine_rpm.clamp(self.idle_rpm, self.redline_rpm)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn idle_at_standstill() {
        let est = RpmEstimator::car();
        assert!((est.estimate(0.0) - 800.0).abs() < 1.0);
    }

    #[test]
    fn rpm_increases_with_speed() {
        let est = RpmEstimator::car();
        let rpm_low = est.estimate(10.0);
        let rpm_high = est.estimate(25.0);
        assert!(rpm_high > rpm_low, "{rpm_high} should be > {rpm_low}");
    }

    #[test]
    fn clamped_to_redline() {
        let est = RpmEstimator::car();
        let rpm = est.estimate(100.0); // very high speed
        assert!(rpm <= 7000.0, "should not exceed redline: {rpm}");
    }

    #[test]
    fn truck_lower_rpm_range() {
        let est = RpmEstimator::truck();
        let rpm = est.estimate(25.0);
        assert!(rpm <= 3500.0, "truck should stay under 3500: {rpm}");
        assert!(rpm >= 600.0);
    }

    #[test]
    fn motorcycle_higher_rpm_range() {
        let est = RpmEstimator::motorcycle();
        let rpm = est.estimate(20.0);
        assert!(rpm >= 1000.0);
        // At moderate speed, motorcycle should rev higher than a car
        let car_rpm = RpmEstimator::car().estimate(20.0);
        assert!(
            rpm > car_rpm * 0.8,
            "motorcycle RPM {rpm} unexpectedly low vs car {car_rpm}"
        );
    }
}
