//! Open-loop engine model **[assumed]** and the sensor curves.
//!
//! The model follows the controls: the starter turns the engine at about
//! 250 rpm, after half a second of cranking it "starts" and idles, and the
//! throttle raises the speed. It does not depend on the ECU's injection and
//! ignition outputs (not decoded yet). Its MAP, battery and O2 behaviour are
//! plausible textbook values, nothing measured.
//!
//! The sensor curves are measured: each ADC channel was swept through the
//! ROM in the emulator and the value the ROM reports in its `21 01` block
//! read back (non-immobiliser GK 2.0 dump). Channels: 0 MAP, 2 front O2,
//! 3 rear O2, 4 battery, 8 EVAP pressure, 10 throttle, 11 coolant, 12 a
//! wheel-speed signal line, 14 intake air. [`Fault`]s override them.

/// What the user controls.
#[derive(Clone, Debug, PartialEq)]
pub struct Controls {
    pub ignition: bool,
    pub starter: bool,
    /// Accelerator, 0-100 %.
    pub throttle: f64,
    pub coolant_c: f64,
    pub intake_c: f64,
    /// Battery at rest, engine off.
    pub battery_v: f64,
    /// Road speed for the open-loop model; the closed-loop engine drives the
    /// car through its gearbox instead (see [`Plant::road_kmh`]).
    pub vehicle_kmh: f64,
    /// Gear: 0 neutral, 1-5 (manual gearbox; the clutch is automatic).
    pub gear: u8,
    /// Brake pedal, 0-100 %.
    pub brake: f64,
    /// Idle speed the model settles at.
    pub idle_rpm: f64,
    /// Fixed engine speed, overriding the model (0 = model). With the
    /// closed-loop engine this is a dyno: the engine is held at this speed
    /// and [`Plant::dyno_nm`] is the torque the brake absorbs.
    pub rpm_override: f64,
    /// The ECU's battery supply (KL30). Off wipes its memory, fault codes
    /// included; the ignition only switches the engine and the K-line.
    pub battery_connected: bool,
    /// Injected faults (wiring faults on sensors).
    pub faults: std::collections::BTreeSet<Fault>,
    /// Stop the engine with the key left on (`SET engine stop`); taken by the
    /// next model step.
    pub stop_request: bool,
    /// Which ECU family's sensor wiring to drive (set from the dump).
    pub family: Family,
    /// Faults that come and go (a loose connector).
    pub intermittent: std::collections::BTreeSet<Fault>,
    /// Time runs this much faster than the wall clock (1-10) while no
    /// tester is connected.
    pub time_factor: f64,
    /// Engine model: closed loop on the ECU's own fuel, spark and idle air
    /// when the dump supports it (`auto`), or always open loop.
    pub open_loop_only: bool,
}

/// ECU families and how their sensors are wired (ADC channels; found with
/// `tools/fault_sweep.py`, emulator-derived).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Family {
    /// SIMK41 (256 KB): MAP on 0, front O2 on 2.
    #[default]
    Simk41,
    /// SIMK43 (512 KB, CVVT): MAF on 0, oil temperature on 6, front O2 on 7.
    Simk43,
}

impl Family {
    pub fn for_rom(rom: &[u8]) -> Self {
        if rom.len() > 256 * 1024 {
            Family::Simk43
        } else {
            Family::Simk41
        }
    }

    fn front_o2(self) -> usize {
        match self {
            Family::Simk41 => 2,
            Family::Simk43 => 7,
        }
    }
}

/// A wiring fault the ECU can detect. The codes are what the
/// non-immobiliser GK 2.0 dump stores for each (emulator-derived, read with
/// `18 00 00 00` after 30 s with the engine idling).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Fault {
    MapShort,
    MapOpen,
    CoolantShort,
    CoolantOpen,
    ThrottleShort,
    ThrottleOpen,
    O2FrontOpen,
    O2RearOpen,
    EvapShort,
    EvapOpen,
    BatteryLow,
    WheelSpeedCircuit,
    CamMissing,
    AbsWheelSensorFl,
    AbsPumpMotor,
    SrsDriverAirbag,
    SrsPassengerAirbag,
    OilTempShort,
    OilTempOpen,
    /// The automatic gearbox computer stops sending on CAN.
    CanGearboxSilent,
    /// The ESP stops sending on CAN.
    CanEspSilent,
    /// No other node on the engine CAN bus (nothing acknowledges).
    CanBusDead,
    /// A cylinder that does not fire (coil or plug lead): no push during
    /// its power stroke, so the crank slows there.
    Misfire1,
    Misfire2,
    Misfire3,
    Misfire4,
    /// The knock sensor's wire is broken: no engine noise reaches the ECU.
    KnockSensorOpen,
    /// Low-octane fuel: the engine knocks under load and the ECU's knock
    /// control retards the ignition.
    BadFuel,
    /// The fuel cap is off: the EVAP system cannot hold a vacuum.
    EvapLeakLarge,
    /// A cracked EVAP hose: the vacuum decays too fast.
    EvapLeakSmall,
}

impl Fault {
    pub const ALL: [Fault; 30] = [
        Fault::MapShort,
        Fault::MapOpen,
        Fault::CoolantShort,
        Fault::CoolantOpen,
        Fault::ThrottleShort,
        Fault::ThrottleOpen,
        Fault::O2FrontOpen,
        Fault::O2RearOpen,
        Fault::EvapShort,
        Fault::EvapOpen,
        Fault::BatteryLow,
        Fault::WheelSpeedCircuit,
        Fault::CamMissing,
        Fault::AbsWheelSensorFl,
        Fault::AbsPumpMotor,
        Fault::SrsDriverAirbag,
        Fault::SrsPassengerAirbag,
        Fault::OilTempShort,
        Fault::OilTempOpen,
        Fault::CanGearboxSilent,
        Fault::CanEspSilent,
        Fault::CanBusDead,
        Fault::Misfire1,
        Fault::Misfire2,
        Fault::Misfire3,
        Fault::Misfire4,
        Fault::KnockSensorOpen,
        Fault::BadFuel,
        Fault::EvapLeakLarge,
        Fault::EvapLeakSmall,
    ];

    /// The cylinder that misfires (1-4), for misfire faults.
    pub fn misfire_cylinder(self) -> Option<usize> {
        match self {
            Fault::Misfire1 => Some(1),
            Fault::Misfire2 => Some(2),
            Fault::Misfire3 => Some(3),
            Fault::Misfire4 => Some(4),
            _ => None,
        }
    }

    /// Name used on the socket (`SET fault.NAME on`).
    pub fn name(self) -> &'static str {
        match self {
            Fault::MapShort => "map_short",
            Fault::MapOpen => "map_open",
            Fault::CoolantShort => "coolant_short",
            Fault::CoolantOpen => "coolant_open",
            Fault::ThrottleShort => "throttle_short",
            Fault::ThrottleOpen => "throttle_open",
            Fault::O2FrontOpen => "o2_front_open",
            Fault::O2RearOpen => "o2_rear_open",
            Fault::EvapShort => "evap_short",
            Fault::EvapOpen => "evap_open",
            Fault::BatteryLow => "battery_low",
            Fault::WheelSpeedCircuit => "wheel_speed_circuit",
            Fault::CamMissing => "cam_missing",
            Fault::CanGearboxSilent => "can_gearbox",
            Fault::CanEspSilent => "can_esp",
            Fault::CanBusDead => "can_bus",
            Fault::AbsWheelSensorFl => "abs_wheel_sensor_fl",
            Fault::AbsPumpMotor => "abs_pump_motor",
            Fault::SrsDriverAirbag => "srs_driver_airbag",
            Fault::SrsPassengerAirbag => "srs_passenger_airbag",
            Fault::OilTempShort => "oil_temp_short",
            Fault::OilTempOpen => "oil_temp_open",
            Fault::Misfire1 => "misfire_1",
            Fault::Misfire2 => "misfire_2",
            Fault::Misfire3 => "misfire_3",
            Fault::Misfire4 => "misfire_4",
            Fault::KnockSensorOpen => "knock_sensor_open",
            Fault::BadFuel => "bad_fuel",
            Fault::EvapLeakLarge => "evap_leak_large",
            Fault::EvapLeakSmall => "evap_leak_small",
        }
    }

    pub fn from_name(n: &str) -> Option<Fault> {
        Fault::ALL.into_iter().find(|f| f.name() == n)
    }

    /// What is wrong, for people.
    pub fn label(self) -> &'static str {
        match self {
            Fault::MapShort => "MAP/MAF sensor shorted to ground",
            Fault::MapOpen => "MAP/MAF sensor open circuit",
            Fault::CoolantShort => "Coolant sensor shorted",
            Fault::CoolantOpen => "Coolant sensor open circuit",
            Fault::ThrottleShort => "Throttle sensor shorted",
            Fault::ThrottleOpen => "Throttle sensor open circuit",
            Fault::O2FrontOpen => "Front O2 sensor open circuit",
            Fault::O2RearOpen => "Rear O2 sensor open circuit",
            Fault::EvapShort => "EVAP pressure sensor shorted",
            Fault::EvapOpen => "EVAP pressure sensor open circuit",
            Fault::BatteryLow => "Battery sense line at 0 V",
            Fault::WheelSpeedCircuit => "Wheel speed signal line (ADC 12) open",
            Fault::CamMissing => "Cam sensor signal missing",
            Fault::CanGearboxSilent => "CAN: gearbox computer silent",
            Fault::CanEspSilent => "CAN: ESP silent",
            Fault::CanBusDead => "CAN: no other node on the bus",
            Fault::AbsWheelSensorFl => "ABS: front-left wheel sensor open",
            Fault::AbsPumpMotor => "ABS: pump motor circuit",
            Fault::SrsDriverAirbag => "Airbag: driver bag resistance high",
            Fault::SrsPassengerAirbag => "Airbag: passenger bag resistance high",
            Fault::OilTempShort => "Oil temp sensor shorted (SIMK43)",
            Fault::OilTempOpen => "Oil temp sensor open circuit (SIMK43)",
            Fault::Misfire1 => "Cylinder 1 misfires (coil or plug lead)",
            Fault::Misfire2 => "Cylinder 2 misfires (coil or plug lead)",
            Fault::Misfire3 => "Cylinder 3 misfires (coil or plug lead)",
            Fault::Misfire4 => "Cylinder 4 misfires (coil or plug lead)",
            Fault::KnockSensorOpen => "Knock sensor open circuit",
            Fault::BadFuel => "Low-octane fuel: knocks under load",
            Fault::EvapLeakLarge => "Fuel cap off (EVAP large leak)",
            Fault::EvapLeakSmall => "Cracked EVAP hose (small leak)",
        }
    }

    /// The code the ECU stores for it (emulator-derived).
    pub fn code(self) -> &'static str {
        match self {
            Fault::MapShort => "P0107",
            Fault::MapOpen => "P0108",
            Fault::CoolantShort => "P0117",
            Fault::CoolantOpen => "P0118",
            Fault::ThrottleShort => "P0122",
            Fault::ThrottleOpen => "P0123",
            Fault::O2FrontOpen => "P0132",
            Fault::O2RearOpen => "P0138",
            Fault::EvapShort => "P0452",
            Fault::EvapOpen => "P0453",
            Fault::BatteryLow => "P0560",
            Fault::WheelSpeedCircuit => "P1502",
            Fault::CamMissing => "P0340",
            // P1602 on some dumps, P0600 on others; manual-gearbox dumps
            // store nothing [verified in the emulator]
            Fault::CanGearboxSilent | Fault::CanBusDead => "P1602/P0600",
            Fault::CanEspSilent => "–",
            Fault::AbsWheelSensorFl => "C1200",
            Fault::AbsPumpMotor => "C2402",
            Fault::SrsDriverAirbag => "B1346",
            Fault::SrsPassengerAirbag => "B1352",
            Fault::OilTempShort => "P0197",
            Fault::OilTempOpen => "P0198",
            Fault::Misfire1 => "P0301",
            Fault::Misfire2 => "P0302",
            Fault::Misfire3 => "P0303",
            Fault::Misfire4 => "P0304",
            Fault::KnockSensorOpen => "P0325",
            Fault::BadFuel => "– (retards timing)",
            Fault::EvapLeakLarge => "P0455",
            Fault::EvapLeakSmall => "P0442",
        }
    }

    /// The ADC override (channel, value) for a wiring fault on a sensor.
    pub fn adc(self, family: Family) -> Option<(usize, u16)> {
        Some(match self {
            Fault::MapShort => (0, 0),
            Fault::MapOpen => (0, 0x3FF),
            Fault::CoolantShort => (11, 0),
            Fault::CoolantOpen => (11, 0x3FF),
            Fault::ThrottleShort => (10, 0),
            Fault::ThrottleOpen => (10, 0x3FF),
            Fault::O2FrontOpen => (family.front_o2(), 0x3FF),
            Fault::OilTempShort => (6, 0),
            Fault::OilTempOpen => (6, 0x3FF),
            Fault::O2RearOpen => (3, 0x3FF),
            Fault::EvapShort => (8, 0),
            Fault::EvapOpen => (8, 0x3FF),
            Fault::BatteryLow => (4, 0),
            Fault::WheelSpeedCircuit => (12, 0x3FF),
            Fault::CamMissing
            | Fault::Misfire1
            | Fault::Misfire2
            | Fault::Misfire3
            | Fault::Misfire4
            | Fault::KnockSensorOpen
            | Fault::BadFuel
            | Fault::EvapLeakLarge
            | Fault::EvapLeakSmall
            | Fault::CanGearboxSilent
            | Fault::CanEspSilent
            | Fault::CanBusDead
            | Fault::AbsWheelSensorFl
            | Fault::AbsPumpMotor
            | Fault::SrsDriverAirbag
            | Fault::SrsPassengerAirbag => return None,
        })
    }
}

impl Default for Controls {
    fn default() -> Self {
        Self {
            ignition: false,
            starter: false,
            throttle: 0.0,
            coolant_c: 20.0,
            intake_c: 20.0,
            battery_v: 12.6,
            vehicle_kmh: 0.0,
            gear: 0,
            brake: 0.0,
            idle_rpm: 800.0,
            rpm_override: 0.0,
            battery_connected: true,
            faults: Default::default(),
            stop_request: false,
            family: Family::Simk41,
            intermittent: Default::default(),
            time_factor: 1.0,
            open_loop_only: false,
        }
    }
}

impl Controls {
    /// Set one control from text (`SET name value`).
    pub fn set(&mut self, name: &str, value: &str) -> Result<(), String> {
        let on = || match value {
            "on" | "1" | "true" => Ok(true),
            "off" | "0" | "false" => Ok(false),
            v => Err(format!("{name}: expected on/off, got {v:?}")),
        };
        let num = |lo: f64, hi: f64| -> Result<f64, String> {
            let v: f64 = value.parse().map_err(|e| format!("{name}: {e}"))?;
            if (lo..=hi).contains(&v) {
                Ok(v)
            } else {
                Err(format!("{name}: {v} is outside {lo}..{hi}"))
            }
        };
        match name {
            "ignition" => self.ignition = on()?,
            "starter" => self.starter = on()?,
            "throttle" => self.throttle = num(0.0, 100.0)?,
            "coolant" => self.coolant_c = num(-15.0, 135.0)?,
            "intake" => self.intake_c = num(-15.0, 135.0)?,
            "battery" => self.battery_v = num(0.0, 24.0)?,
            "speed" => self.vehicle_kmh = num(0.0, 250.0)?,
            "gear" => {
                self.gear = match value {
                    "n" | "N" | "neutral" => 0,
                    v => v
                        .parse::<u8>()
                        .ok()
                        .filter(|g| *g <= 5)
                        .ok_or_else(|| format!("gear: n or 1-5, got {v:?}"))?,
                }
            }
            "brake" => self.brake = num(0.0, 100.0)?,
            "idle" => self.idle_rpm = num(500.0, 2000.0)?,
            "rpm" => self.rpm_override = num(0.0, 7000.0)?,
            "battery_connected" => self.battery_connected = on()?,
            "time" => self.time_factor = num(1.0, 10.0)?,
            "model" => match value {
                "auto" | "closed" => self.open_loop_only = false,
                "open" => self.open_loop_only = true,
                v => return Err(format!("model: auto or open, got {v:?}")),
            },
            "engine" if value == "stop" => self.stop_request = true,
            "engine" => return Err(format!("engine: only `stop`, got {value:?}")),
            n if n.starts_with("fault.") => {
                let f = Fault::from_name(&n[6..]).ok_or_else(|| {
                    let all: Vec<&str> = Fault::ALL.iter().map(|f| f.name()).collect();
                    format!("unknown fault {:?} ({})", &n[6..], all.join(", "))
                })?;
                self.faults.remove(&f);
                self.intermittent.remove(&f);
                if value == "intermittent" {
                    self.intermittent.insert(f);
                } else if on()? {
                    self.faults.insert(f);
                }
            }
            n => return Err(format!("unknown control {n:?}")),
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Engine {
    Off,
    Cranking,
    Running,
}

impl Engine {
    pub fn name(self) -> &'static str {
        match self {
            Engine::Off => "off",
            Engine::Cranking => "cranking",
            Engine::Running => "running",
        }
    }
}

/// The model's state and outputs.
#[derive(Clone, Debug)]
pub struct Plant {
    pub engine: Engine,
    pub rpm: f64,
    cranked_s: f64,
    t: f64,
    /// Closed loop: the last step used the ECU's outputs.
    pub closed_loop: bool,
    /// Closed loop state: manifold pressure (kPa), mixture (lambda), front
    /// O2 voltage (mV), and a fuel cut until this time (engine stop).
    pub map_kpa: f64,
    pub lambda: f64,
    o2_mv: f64,
    o2_rear_mv: f64,
    cut_until: f64,
    /// Car speed, m/s (closed-loop engine with gearbox).
    pub v: f64,
    /// The clutch is locked (engine and wheels turn together).
    pub clutch_locked: bool,
    /// Combustion-to-combustion variation: a slowly wandering torque
    /// factor (-1..1) and its random source.
    rough: f64,
    seed: u64,
    /// Engine torque at the crank net of friction, last step, in the
    /// model's units x 40 (tuned for how fast the engine revs, not a
    /// measured torque curve; friction is high) [assumed].
    pub dyno_nm: f64,
    /// EVAP system (fuel tank and canister) pressure against the
    /// atmosphere, kPa (negative: vacuum), and the ECU's commands that move
    /// it: purge valve duty (0-1) and whether the system is sealed (its
    /// leak test closes the canister vent).
    pub evap_kpa: f64,
    pub evap_purge: f64,
    pub evap_sealed: bool,
}

/// Drivetrain [assumed: plausible GK 2.0 manual figures]: gear ratios,
/// final drive, wheel radius (205/55 R16), mass with driver.
pub const GEARS: [f64; 5] = [3.62, 1.95, 1.37, 1.03, 0.84];
pub const FINAL_DRIVE: f64 = 4.06;
pub const WHEEL_R: f64 = 0.316;
pub const MASS_KG: f64 = 1_350.0;
/// Engine torque per unit of the model's net torque, and the engine's
/// inertia that makes one unit 600 rpm/s when free.
const NM_PER_UNIT: f64 = 40.0;
const ENGINE_J: f64 = NM_PER_UNIT / (600.0 * std::f64::consts::TAU / 60.0);

/// Sensor values the ECU sees, as engineering values and ADC counts.
#[derive(Clone, Debug, PartialEq)]
pub struct Sensors {
    pub battery_v: f64,
    pub map_kpa: f64,
    pub o2_front_mv: f64,
    pub o2_rear_mv: f64,
    pub throttle_deg: f64,
    /// (ADC channel, 10-bit value)
    pub adc: Vec<(usize, u16)>,
}

impl Default for Plant {
    fn default() -> Self {
        Self {
            engine: Engine::Off,
            rpm: 0.0,
            cranked_s: 0.0,
            t: 0.0,
            closed_loop: false,
            map_kpa: 101.0,
            lambda: 1.0,
            o2_mv: 450.0,
            o2_rear_mv: 450.0,
            cut_until: 0.0,
            v: 0.0,
            clutch_locked: false,
            rough: 0.0,
            seed: 0x9e37_79b9_7f4a_7c15,
            dyno_nm: 0.0,
            evap_kpa: 0.0,
            evap_purge: 0.0,
            evap_sealed: false,
        }
    }
}

/// Cranking speed.
pub const CRANK_RPM: f64 = 250.0;
/// Cranking time after which releasing the starter leaves it running.
pub const START_S: f64 = 0.5;

impl Plant {
    /// Advance by `dt` seconds.
    pub fn step(&mut self, c: &Controls, dt: f64) {
        self.t += dt;
        if c.stop_request && !c.starter {
            // stalled with the key on: it stays off until cranked again
            self.engine = Engine::Off;
            self.cranked_s = 0.0;
        }
        self.engine = match (self.engine, c.ignition, c.starter) {
            (_, false, _) => Engine::Off,
            (Engine::Running, true, _) => Engine::Running,
            (_, true, true) => Engine::Cranking,
            (Engine::Cranking, true, false) if self.cranked_s >= START_S => Engine::Running,
            (_, true, false) => Engine::Off,
        };
        if self.engine == Engine::Cranking {
            self.cranked_s += dt;
        } else {
            self.cranked_s = 0.0;
        }
        let target = match self.engine {
            Engine::Off => 0.0,
            Engine::Cranking => CRANK_RPM,
            Engine::Running if c.rpm_override > 0.0 => c.rpm_override,
            Engine::Running => {
                // a little faster when cold, then the throttle on top
                let cold = ((40.0 - c.coolant_c) / 60.0).clamp(0.0, 1.0) * 400.0;
                c.idle_rpm + cold + c.throttle / 100.0 * (6500.0 - c.idle_rpm)
            }
        };
        // first-order response: 0.3 s up, 0.6 s down
        let tau = if target > self.rpm { 0.3 } else { 0.6 };
        self.rpm += (target - self.rpm) * (dt / tau).min(1.0);
        if target == 0.0 && self.rpm < 30.0 {
            self.rpm = 0.0;
        }
    }

    /// Advance by `dt` seconds on the ECU's own outputs [assumed physics,
    /// calibrated to the GK 2.0 2003 dump: at 32 kPa its injection is 3.07
    /// ms, and torque balances friction at 830 rpm, its target idle, with
    /// its own 27 % idle air]. `fueled`: the ECU fired its injectors in the
    /// last 0.3 s.
    pub fn step_closed(
        &mut self,
        c: &Controls,
        dt: f64,
        o: &crate::ecu_view::Outputs,
        fueled: bool,
    ) {
        self.t += dt;
        self.closed_loop = true;
        // engine stop: no combustion until it is cranked again
        if c.stop_request && !c.starter {
            self.cut_until = f64::INFINITY;
        }
        if c.starter {
            self.cut_until = 0.0;
        }
        // manifold: throttle plus idle air against the engine's pumping
        let a = (c.throttle / 100.0).powf(1.5) * 25.0 + o.idle_air_pct / 100.0 * 1.43 + 0.02;
        let target = 101.0 * a / (a + self.rpm.max(0.0) / 1000.0);
        self.map_kpa += (target - self.map_kpa) * (dt / 0.08).min(1.0);
        // mixture: air from pressure, fuel from the ECU's injection time
        let fuel = o.injection_ms + 0.65;
        let burning = c.ignition && fueled && self.t >= self.cut_until && fuel > 0.7;
        self.lambda = if burning {
            (self.map_kpa / 32.7 * breathing(self.rpm)) / (fuel / 3.83)
        } else {
            9.9
        };
        let eff_mix = (1.0 - ((self.lambda - 1.0) / 0.6).powi(2)).clamp(0.0, 1.0);
        let eff_spark = (1.0 - ((o.advance_deg - 14.0) / 45.0).powi(2)).clamp(0.3, 1.0);
        // misfiring cylinders give no torque
        let dead = c
            .faults
            .iter()
            .filter(|f| f.misfire_cylinder().is_some())
            .count();
        let firing = (4 - dead.min(4)) as f64 / 4.0;
        // no two combustions are alike: the torque wanders by a few percent,
        // so idle speed is never perfectly flat (the GK ECU's after-start
        // idle waits for the speed to sag before it closes its idle loop)
        self.seed ^= self.seed << 13;
        self.seed ^= self.seed >> 7;
        self.seed ^= self.seed << 17;
        let r = (self.seed % 2001) as f64 / 1000.0 - 1.0;
        // Ornstein-Uhlenbeck: unit variance, correlated over ~0.4 s
        let tau = 0.4;
        self.rough += -self.rough * (dt / tau).min(1.0) + r * 3f64.sqrt() * (2.0 * dt / tau).sqrt();
        self.rough = self.rough.clamp(-3.0, 3.0);
        let torque = if burning && self.rpm > 80.0 {
            1.4 * self.map_kpa / 32.0 * eff_mix * eff_spark * firing * (1.0 + 0.03 * self.rough)
        } else {
            0.0
        };
        // friction, steeper past 6500 rpm
        let friction = if self.rpm > 0.0 {
            0.4 + 0.6 * self.rpm / 830.0 + ((self.rpm - 6500.0).max(0.0) / 200.0).powi(2)
        } else {
            0.0
        };
        self.dyno_nm = (torque - friction) * NM_PER_UNIT;
        self.step_evap(c, dt);
        if c.rpm_override > 0.0 && (burning || self.rpm > 400.0) && c.ignition {
            // on the dyno: it holds the speed (and motors the engine through
            // a fuel cut), the car stays put
            self.rpm = c.rpm_override;
            self.v = 0.0;
            self.clutch_locked = false;
        } else {
            self.drive(c, dt, self.dyno_nm);
        }
        if c.ignition && c.starter && self.rpm < CRANK_RPM {
            self.rpm += (CRANK_RPM - self.rpm) * (dt / 0.2).min(1.0);
        }
        self.rpm = self.rpm.max(0.0);
        // pushed by the wheels on overrun (fuel cut) it still counts as running
        let turning = burning || (self.clutch_locked && self.rpm > 700.0 && c.ignition);
        self.engine = if turning && self.rpm > 400.0 {
            Engine::Running
        } else if c.ignition && c.starter {
            Engine::Cranking
        } else {
            Engine::Off
        };
        // front O2: rich above 1 V-ish, lean below, a little lag
        // front O2: rich ~800 mV, lean ~100 mV; turned without fuel (overrun
        // fuel cut) it sees plain air and reads ~40 mV; stopped and cooling
        // it drifts to the ECU's bias of ~450 mV
        let pumping = !burning && self.rpm > 300.0;
        let o2 = if pumping {
            40.0
        } else if !burning {
            450.0
        } else if self.lambda < 1.0 {
            800.0
        } else {
            100.0
        };
        self.o2_mv += (o2 - self.o2_mv) * (dt / 0.06).min(1.0);
        // rear O2 behind a working catalyst: the converter's oxygen storage
        // evens out the switching (steady ~650 mV), but a fuel cut empties
        // it within a few seconds and the rear sensor goes lean too
        let rear = if pumping {
            40.0
        } else if burning {
            if self.lambda < 1.0 { 700.0 } else { 600.0 }
        } else {
            450.0
        };
        self.o2_rear_mv += (rear - self.o2_rear_mv) * (dt / 1.5).min(1.0);
    }

    /// Engine and car through the gearbox for `dt` s; `engine_nm` is the
    /// engine's net torque (combustion minus friction).
    fn drive(&mut self, c: &Controls, dt: f64, engine_nm: f64) {
        let w_e = self.rpm * std::f64::consts::TAU / 60.0;
        // resistance at the wheels: rolling, air, brakes
        let rolling = if self.v > 0.0 {
            0.012 * MASS_KG * 9.81
        } else {
            0.0
        };
        let air = 0.5 * 1.2 * 0.62 * self.v * self.v;
        let brake = if self.v > 0.0 {
            c.brake / 100.0 * 0.9 * MASS_KG * 9.81
        } else {
            0.0
        };
        let road = rolling + air + brake;
        if c.gear == 0 || self.v < 0.0 {
            self.clutch_locked = false;
            self.rpm += engine_nm / ENGINE_J * dt * 60.0 / std::f64::consts::TAU;
            self.v = (self.v - road / MASS_KG * dt).max(0.0);
            return;
        }
        let g = GEARS[c.gear as usize - 1] * FINAL_DRIVE;
        let w_w = self.v / WHEEL_R * g; // engine speed the wheels ask for
        let rpm_w = w_w * 60.0 / std::f64::consts::TAU;
        if self.clutch_locked && rpm_w < 700.0 {
            self.clutch_locked = false; // the automatic clutch opens near stall
        }
        if self.clutch_locked {
            // engine and car as one inertia
            let j = ENGINE_J + MASS_KG * (WHEEL_R / g).powi(2);
            let w = w_e.max(w_w) + (engine_nm - road * WHEEL_R / g) / j * dt;
            self.rpm = (w * 60.0 / std::f64::consts::TAU).max(0.0);
            self.v = (w / g * WHEEL_R).max(0.0);
            return;
        }
        // slipping clutch: pulling away it engages with the accelerator,
        // above 700 rpm at the wheels fully
        let engage = if rpm_w < 700.0 {
            (c.throttle / 15.0).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let tc = engage * ((w_e - w_w) * 20.0).clamp(-300.0, 300.0);
        self.rpm += (engine_nm - tc) / ENGINE_J * dt * 60.0 / std::f64::consts::TAU;
        self.v = (self.v + (tc * g / WHEEL_R - road) / MASS_KG * dt).max(0.0);
        let rpm_w = self.v / WHEEL_R * g * 60.0 / std::f64::consts::TAU;
        if engage >= 1.0 && rpm_w >= 700.0 && (self.rpm - rpm_w).abs() < 40.0 {
            self.clutch_locked = true;
            self.rpm = rpm_w;
        }
    }

    /// Road speed, km/h: from the car in closed loop, the control otherwise.
    pub fn road_kmh(&self, c: &Controls) -> f64 {
        if self.closed_loop {
            self.v * 3.6
        } else {
            c.vehicle_kmh
        }
    }

    /// The EVAP system (tank and canister): the purge valve draws it
    /// towards manifold pressure, levelling off as the canister and lines
    /// limit the flow; with the canister vent open it is back at the
    /// atmosphere within a second; sealed, it holds apart from a slow leak
    /// (or a fast one with a leak fault) and fuel vapour building pressure.
    /// Rates are plausible and fitted to the GK 2.0 2003 dump's leak test
    /// (its pull-down rate check), not measured [assumed].
    fn step_evap(&mut self, c: &Controls, dt: f64) {
        const FLOW: f64 = 0.007; // kPa/s per kPa of manifold vacuum, valve open
        const LIMIT_KPA: f64 = 2.5;
        let manifold_vac = (101.0 - self.map_kpa).max(0.0);
        // a solenoid valve: below ~6 % duty it does not open
        let open = ((self.evap_purge - 0.06) / 0.94).max(0.0);
        let room = (1.0 + self.evap_kpa / LIMIT_KPA).max(0.0);
        let mut dp = -open * FLOW * manifold_vac * room;
        if self.evap_sealed {
            let leak_tau = if c.faults.contains(&Fault::EvapLeakLarge) {
                2.0
            } else if c.faults.contains(&Fault::EvapLeakSmall) {
                25.0
            } else {
                2000.0
            };
            dp += -self.evap_kpa / leak_tau + 0.001;
        } else {
            dp += -self.evap_kpa / 0.5;
        }
        self.evap_kpa = (self.evap_kpa + dp * dt).clamp(-6.0, 2.0);
    }

    /// The coolant sensor's temperature: the set value, plus the thermostat
    /// cycling a hot running engine shows (it opens and closes, a few
    /// degrees either way over about a minute). The GK ECU checks the
    /// coolant moves once the engine has made enough heat (P0116 with a
    /// perfectly steady reading).
    pub fn coolant_reading(&self, c: &Controls) -> f64 {
        let hot = self.engine == Engine::Running && c.coolant_c >= 75.0;
        let ripple = if hot {
            2.5 * (self.t * std::f64::consts::TAU / 60.0).sin()
        } else {
            0.0
        };
        c.coolant_c + ripple
    }

    /// Sensor values for the controls and the current state.
    pub fn sensors(&self, c: &Controls) -> Sensors {
        let running = self.engine == Engine::Running;
        let battery_v = match self.engine {
            _ if !c.ignition => c.battery_v,
            Engine::Cranking => c.battery_v - 2.0,
            Engine::Running => (c.battery_v + 1.5).max(13.8),
            Engine::Off => c.battery_v - 0.2,
        };
        let map_kpa = if self.closed_loop {
            self.map_kpa
        } else {
            match self.engine {
                Engine::Off => 101.0,
                Engine::Cranking => 90.0,
                Engine::Running => 32.0 + c.throttle * 0.69,
            }
        };
        let warm = c.coolant_c > 40.0;
        // The SIMK43 sets P0101 when the front O2 switches on its own: its
        // trim learning expects the sensor to follow its fuel corrections
        // (closed loop, not modelled yet), so it gets a steady signal.
        let o2_front_mv = if self.closed_loop {
            self.o2_mv
        } else if running && warm && c.family == Family::Simk41 {
            // closed loop switching about once a second
            if ((self.t * 2.0) as u64).is_multiple_of(2) {
                120.0
            } else {
                780.0
            }
        } else {
            450.0
        };
        let o2_rear_mv = if self.closed_loop {
            self.o2_rear_mv
        } else if running && warm {
            650.0
        } else {
            450.0
        };
        let throttle_deg = c.throttle / 100.0 * 82.0;
        // SIMK43: a MAF sensor instead of MAP (about 1 V standing, rising
        // with load [assumed curve]), oil temperature like the coolant
        let maf_v = if running {
            1.3 + c.throttle / 100.0 * 2.8 + plant_rpm_volts(self.rpm)
        } else {
            1.0
        };
        let first = match c.family {
            Family::Simk41 => vec![(0, adc_map(map_kpa)), (2, adc_o2(o2_front_mv))],
            Family::Simk43 => vec![
                (0, clamp10(maf_v / 5.0 * 1023.0)),
                (6, adc_ntc(c.coolant_c)),
                (7, adc_o2(o2_front_mv)),
            ],
        };
        let adc = vec![
            (3, adc_o2(o2_rear_mv)),
            (4, adc_battery(battery_v)),
            (10, adc_throttle(throttle_deg)),
            (11, adc_ntc(self.coolant_reading(c))),
            (14, adc_ntc(c.intake_c)),
            // EVAP pressure: mid-scale at atmospheric, 100 counts per kPa
            // [assumed: the ECU's test reads it within about +-2.5 kPa];
            // the wheel-speed signal line: mid-scale is within
            // range for the ECU (nothing else known about it)
            (8, clamp10(512.0 + self.evap_kpa * 100.0)),
            (12, 0x200),
        ];
        let mut adc: Vec<(usize, u16)> = first.into_iter().chain(adc).collect();
        for f in &c.faults {
            if let Some((ch, v)) = f.adc(c.family)
                && let Some(slot) = adc.iter_mut().find(|(c, _)| *c == ch)
            {
                slot.1 = v;
            }
        }
        Sensors {
            battery_v,
            map_kpa,
            o2_front_mv,
            o2_rear_mv,
            throttle_deg,
            adc,
        }
    }
}

fn clamp10(v: f64) -> u16 {
    v.round().clamp(0.0, 1023.0) as u16
}

/// Battery: the ROM reports 1.625 V per 64 counts (0.0254 V/count).
pub fn adc_battery(v: f64) -> u16 {
    clamp10(v / (1.625 / 64.0))
}

/// MAP: the ROM's pressure word (0.00120317 psi per bit) rises 14.555 per
/// count from 1876 at count 128 (linear between counts 128 and 896).
pub fn adc_map(kpa: f64) -> u16 {
    let raw = kpa / 6.894_76 / 0.001_203_17;
    clamp10(128.0 + (raw - 1876.0) / 14.555)
}

/// Throttle: 0° up to count 256, then 0.1171875°/count (82.5° at 960).
pub fn adc_throttle(deg: f64) -> u16 {
    clamp10(256.0 + deg.clamp(0.0, 82.5) / 0.117_187_5)
}

/// O2 sensors: 4.878 mV per count.
pub fn adc_o2(mv: f64) -> u16 {
    clamp10(mv / (5000.0 / 1025.0))
}

/// Coolant and intake air (NTC; the two channels read the same within a
/// degree): count -> °C as the ROM reports it.
const NTC: [(u16, f64); 15] = [
    (64, 138.0),
    (128, 118.5),
    (192, 99.75),
    (256, 85.5),
    (320, 75.0),
    (384, 65.25),
    (448, 57.75),
    (512, 49.5),
    (576, 42.0),
    (640, 34.5),
    (704, 27.75),
    (768, 20.25),
    (832, 10.5),
    (896, 0.0),
    (960, -15.0),
];

pub fn adc_ntc(c: f64) -> u16 {
    let c = c.clamp(NTC[14].1, NTC[0].1);
    for w in NTC.windows(2) {
        let ((a0, t0), (a1, t1)) = (w[0], w[1]);
        if c <= t0 && c >= t1 {
            let f = (t0 - c) / (t0 - t1);
            return clamp10(a0 as f64 + f * (a1 - a0) as f64);
        }
    }
    NTC[14].0
}

/// The knock processor's integrator output the ECU samples once per
/// combustion on ADC channel 15: (level, spread) in counts. Engine noise
/// grows with speed; the ECU checks it stays within its window and is not
/// constant (a broken sensor wire sets P0325). With bad fuel under load some
/// combustions knock (`burst`, drawn by the caller): a spike well above the
/// background, which the ECU's knock control answers by retarding the
/// ignition [levels assumed; the window, 5-231 after the ECU's scaling, is
/// from the dump].
pub fn knock_noise(c: &Controls, p: &Plant, burst: bool) -> Option<(u16, u16)> {
    if p.rpm < 300.0 || c.faults.contains(&Fault::KnockSensorOpen) {
        return None;
    }
    let level = 0x80 as f64 + p.rpm / 6500.0 * 0x100 as f64;
    if burst && knocking(c, p) {
        return Some(((level * 4.0).min(1000.0) as u16, 0x40));
    }
    Some((level as u16, (level / 2.0) as u16))
}

/// Bad fuel knocks at high load.
pub fn knocking(c: &Controls, p: &Plant) -> bool {
    c.faults.contains(&Fault::BadFuel) && p.map_kpa > 55.0 && p.rpm > 1200.0
}

/// Air per cycle at constant manifold pressure, relative to 800 rpm: the
/// ECU's own fuel per cycle at 32.7 kPa across engine speed (GK 2.0 2003
/// dump, warm, trims at zero), so that its steady-state mixture is
/// stoichiometric. Below 700 rpm the ECU is not regulating idle yet.
fn breathing(rpm: f64) -> f64 {
    const PTS: [(f64, f64); 8] = [
        (400.0, 0.92),
        (500.0, 0.89),
        (650.0, 0.86),
        (800.0, 1.0),
        (1200.0, 1.03),
        (2000.0, 1.01),
        (3000.0, 1.04),
        (4500.0, 1.20),
    ];
    if rpm <= PTS[0].0 {
        return PTS[0].1;
    }
    for w in PTS.windows(2) {
        let ((r0, v0), (r1, v1)) = (w[0], w[1]);
        if rpm <= r1 {
            return v0 + (v1 - v0) * (rpm - r0) / (r1 - r0);
        }
    }
    PTS[7].1
}

/// Extra MAF voltage from engine speed (more air at higher rpm) [assumed].
fn plant_rpm_volts(rpm: f64) -> f64 {
    (rpm / 6500.0).clamp(0.0, 1.0) * 0.8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn knock_noise_follows_the_engine_and_the_faults() {
        let mut c = Controls::default();
        let mut p = Plant::default();
        assert_eq!(knock_noise(&c, &p, false), None, "engine stopped");
        p.rpm = 2500.0;
        p.map_kpa = 90.0;
        let (quiet, spread) = knock_noise(&c, &p, true).unwrap();
        assert!(spread > 0, "noise, not a constant");
        c.faults.insert(Fault::BadFuel);
        let (knock, _) = knock_noise(&c, &p, true).unwrap();
        assert!(knock > 3 * quiet, "a knock burst");
        assert_eq!(knock_noise(&c, &p, false).unwrap().0, quiet);
        p.map_kpa = 40.0;
        assert_eq!(knock_noise(&c, &p, true).unwrap().0, quiet, "light load");
        c.faults.insert(Fault::KnockSensorOpen);
        assert_eq!(knock_noise(&c, &p, true), None);
    }

    #[test]
    fn curves_hit_the_measured_points() {
        assert_eq!(adc_battery(13.0), 512);
        assert_eq!(adc_ntc(49.5), 512);
        assert_eq!(adc_ntc(20.25), 768);
        assert_eq!(adc_throttle(30.0), 512);
        // 7465 * 0.00120317 psi = 61.9 kPa at count 512
        assert_eq!(adc_map(7465.0 * 0.001_203_17 * 6.894_76), 512);
    }

    #[test]
    fn start_sequence() {
        let mut p = Plant::default();
        let mut c = Controls {
            ignition: true,
            ..Default::default()
        };
        p.step(&c, 0.1);
        assert_eq!(p.engine, Engine::Off);
        c.starter = true;
        for _ in 0..10 {
            p.step(&c, 0.1);
        }
        assert_eq!(p.engine, Engine::Cranking);
        assert!((p.rpm - CRANK_RPM).abs() < 20.0);
        c.starter = false;
        for _ in 0..30 {
            p.step(&c, 0.1);
        }
        assert_eq!(p.engine, Engine::Running);
        assert!(p.rpm > 900.0, "cold idle is raised: {}", p.rpm);
        c.ignition = false;
        for _ in 0..50 {
            p.step(&c, 0.1);
        }
        assert_eq!((p.engine, p.rpm), (Engine::Off, 0.0));
    }

    #[test]
    fn faults_override_their_sensor() {
        let mut c = Controls::default();
        c.set("fault.coolant_open", "on").unwrap();
        let s = Plant::default().sensors(&c);
        assert!(s.adc.contains(&(11, 0x3FF)));
        c.set("fault.coolant_open", "off").unwrap();
        assert!(!Plant::default().sensors(&c).adc.contains(&(11, 0x3FF)));
        assert!(c.set("fault.nonsense", "on").is_err());
        for f in Fault::ALL {
            assert_eq!(Fault::from_name(f.name()), Some(f));
        }
    }

    #[test]
    fn engine_stops_with_the_key_on() {
        let mut p = Plant::default();
        let mut c = Controls {
            ignition: true,
            starter: true,
            ..Default::default()
        };
        for _ in 0..10 {
            p.step(&c, 0.1);
        }
        c.starter = false;
        p.step(&c, 0.1);
        assert_eq!(p.engine, Engine::Running);
        c.set("engine", "stop").unwrap();
        p.step(&c, 0.1);
        c.stop_request = false;
        for _ in 0..30 {
            p.step(&c, 0.1);
        }
        assert_eq!((p.engine, p.rpm), (Engine::Off, 0.0));
        assert!(c.ignition, "key still on");
    }

    /// A stand-in ECU: injects for the measured air (stoichiometric) and
    /// holds idle at 830 rpm with its idle air, as the dump does.
    fn ecu(p: &Plant, isc: &mut f64) -> crate::ecu_view::Outputs {
        if p.rpm > 700.0 {
            *isc = (*isc + (830.0 - p.rpm) * 0.0005).clamp(5.0, 60.0);
        }
        crate::ecu_view::Outputs {
            injection_ms: p.map_kpa / 32.7 * breathing(p.rpm) * 3.83 - 0.65,
            advance_deg: 12.0,
            idle_air_pct: *isc,
            target_idle: 830.0,
        }
    }

    #[test]
    fn the_dyno_holds_the_speed_even_through_a_fuel_cut() {
        let (mut p, mut isc) = (Plant::default(), 27.0);
        let mut c = Controls {
            ignition: true,
            starter: true,
            ..Default::default()
        };
        let dt = 0.002;
        for i in 0..5_000 {
            if i == 1000 {
                c.starter = false;
            }
            let o = ecu(&p, &mut isc);
            p.step_closed(&c, dt, &o, true);
        }
        c.rpm_override = 3000.0;
        c.throttle = 60.0;
        for _ in 0..2_000 {
            let o = ecu(&p, &mut isc);
            p.step_closed(&c, dt, &o, true);
        }
        assert_eq!((p.rpm, p.v), (3000.0, 0.0));
        assert!(p.dyno_nm > 0.0, "it pulls: {}", p.dyno_nm);
        // fuel cut: the dyno motors it
        for _ in 0..500 {
            let o = ecu(&p, &mut isc);
            p.step_closed(&c, dt, &o, false);
        }
        assert_eq!(p.rpm, 3000.0);
        assert!(p.dyno_nm < 0.0, "motored: {}", p.dyno_nm);
    }

    #[test]
    fn evap_holds_a_vacuum_unless_it_leaks() {
        let run = |faults: &[Fault]| {
            let mut p = Plant {
                map_kpa: 30.0,
                evap_sealed: true,
                ..Default::default()
            };
            let mut c = Controls::default();
            c.faults.extend(faults.iter().copied());
            p.evap_purge = 0.3; // pull down
            for _ in 0..3000 {
                p.step_evap(&c, 0.002);
            }
            let pulled = p.evap_kpa;
            p.evap_purge = 0.02; // shut (below the valve's dead band)
            for _ in 0..5000 {
                p.step_evap(&c, 0.002);
            }
            (pulled, p.evap_kpa)
        };
        let (pulled, held) = run(&[]);
        assert!(pulled < -0.6, "pulls a vacuum: {pulled}");
        assert!(held < pulled * 0.9, "holds it: {held}");
        let (_, small) = run(&[Fault::EvapLeakSmall]);
        assert!(small > held + 0.1, "small leak decays: {small}");
        let (pulled_large, _) = run(&[Fault::EvapLeakLarge]);
        assert!(pulled_large > -0.3, "cap off: no vacuum: {pulled_large}");
        // vented: back to the atmosphere
        let mut p = Plant {
            evap_kpa: -2.0,
            ..Default::default()
        };
        for _ in 0..2000 {
            p.step_evap(&Controls::default(), 0.002);
        }
        assert!(p.evap_kpa.abs() < 0.05);
    }

    #[test]
    fn hot_coolant_moves_with_the_thermostat() {
        let mut p = Plant::default();
        let c = Controls {
            coolant_c: 90.0,
            ..Default::default()
        };
        assert_eq!(p.coolant_reading(&c), 90.0, "engine off: as set");
        p.engine = Engine::Running;
        let seen: Vec<f64> = (0..60)
            .map(|s| {
                p.t = s as f64;
                p.coolant_reading(&c)
            })
            .collect();
        let (lo, hi) = seen
            .iter()
            .fold((f64::MAX, f64::MIN), |(l, h), &v| (l.min(v), h.max(v)));
        assert!(hi - lo > 4.0 && hi - lo < 6.0, "{lo}..{hi}");
    }

    #[test]
    fn closed_loop_starts_idles_and_stops() {
        let (mut p, mut isc) = (Plant::default(), 27.0);
        let mut c = Controls {
            ignition: true,
            starter: true,
            ..Default::default()
        };
        let dt = 0.002;
        for i in 0..20_000 {
            if i == 1000 {
                c.starter = false;
            }
            let o = ecu(&p, &mut isc);
            p.step_closed(&c, dt, &o, true);
        }
        assert_eq!(p.engine, Engine::Running);
        assert!((p.rpm - 830.0).abs() < 40.0, "idles near target: {}", p.rpm);
        assert!(
            (p.lambda - 1.0).abs() < 0.05,
            "stoichiometric: {}",
            p.lambda
        );
        // no fuel: it stalls
        for _ in 0..3000 {
            let o = ecu(&p, &mut isc);
            p.step_closed(&c, dt, &o, false);
        }
        assert_eq!((p.engine, p.rpm), (Engine::Off, 0.0));
    }

    #[test]
    fn drives_through_the_gears_and_brakes_to_a_stop() {
        let (mut p, mut isc) = (Plant::default(), 27.0);
        let mut c = Controls {
            ignition: true,
            starter: true,
            ..Default::default()
        };
        let dt = 0.002;
        let run = |p: &mut Plant, c: &Controls, secs: f64, isc: &mut f64| {
            for _ in 0..(secs / dt) as usize {
                let o = ecu(p, isc);
                p.step_closed(c, dt, &o, true);
            }
        };
        run(&mut p, &c, 2.0, &mut isc);
        c.starter = false;
        run(&mut p, &c, 10.0, &mut isc);
        assert_eq!(p.engine, Engine::Running);
        // pull away in first, then up to third
        c.gear = 1;
        c.throttle = 40.0;
        run(&mut p, &c, 4.0, &mut isc);
        assert!(p.road_kmh(&c) > 10.0, "moving: {}", p.road_kmh(&c));
        assert!(p.clutch_locked, "clutch engaged");
        c.gear = 2;
        run(&mut p, &c, 4.0, &mut isc);
        c.gear = 3;
        run(&mut p, &c, 4.0, &mut isc);
        let v = p.road_kmh(&c);
        assert!(v > 40.0, "third gear speed: {v}");
        // engine speed matches the wheels in gear
        let expect = p.v / WHEEL_R * GEARS[2] * FINAL_DRIVE * 60.0 / std::f64::consts::TAU;
        assert!((p.rpm - expect).abs() < 5.0);
        // brake to a stop: the clutch opens, the engine keeps idling
        c.throttle = 0.0;
        c.brake = 60.0;
        run(&mut p, &c, 10.0, &mut isc);
        assert_eq!(p.road_kmh(&c), 0.0);
        assert_eq!(p.engine, Engine::Running);
        assert!(!p.clutch_locked);
    }

    #[test]
    fn short_crank_does_not_start() {
        let mut p = Plant::default();
        let mut c = Controls {
            ignition: true,
            starter: true,
            ..Default::default()
        };
        p.step(&c, 0.2);
        c.starter = false;
        p.step(&c, 0.1);
        assert_eq!(p.engine, Engine::Off);
    }
}
