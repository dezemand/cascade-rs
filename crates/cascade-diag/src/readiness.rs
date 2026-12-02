//! OBD-II readiness: mode 01 PID 01, "monitor status since DTCs cleared"
//! (SAE J1979), for a spark-ignition engine.

/// One monitor: supported by the ECU, and complete since codes were cleared.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Monitor {
    pub name: &'static str,
    pub supported: bool,
    pub complete: bool,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Readiness {
    /// Malfunction indicator lamp (check engine) commanded on.
    pub mil: bool,
    /// Emission-related codes stored.
    pub dtc_count: u8,
    pub monitors: Vec<Monitor>,
}

/// Continuous monitors (byte B, bits 0-2 supported, 4-6 incomplete).
const CONTINUOUS: [&str; 3] = ["misfire", "fuel system", "comprehensive components"];
/// Non-continuous spark-ignition monitors (byte C supported, D incomplete).
const SPARK: [&str; 8] = [
    "catalyst",
    "heated catalyst",
    "evaporative system",
    "secondary air",
    "A/C refrigerant",
    "oxygen sensor",
    "oxygen sensor heater",
    "EGR",
];

/// Decode the data of a `41 01 A B C D` answer.
pub fn decode(resp: &[u8]) -> Option<Readiness> {
    let [0x41, 0x01, a, b, c, d, ..] = *resp else {
        return None;
    };
    let mut monitors = Vec::new();
    for (i, name) in CONTINUOUS.iter().enumerate() {
        monitors.push(Monitor {
            name,
            supported: b >> i & 1 == 1,
            complete: b >> (i + 4) & 1 == 0,
        });
    }
    for (i, name) in SPARK.iter().enumerate() {
        monitors.push(Monitor {
            name,
            supported: c >> i & 1 == 1,
            complete: d >> i & 1 == 0,
        });
    }
    Some(Readiness {
        mil: a & 0x80 != 0,
        dtc_count: a & 0x7f,
        monitors,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_j1979_bits() {
        // MIL on, 2 codes; misfire and components supported, components
        // incomplete; catalyst and O2 supported, O2 incomplete
        let r = decode(&[0x41, 0x01, 0x82, 0b0100_0101, 0b0010_0001, 0b0010_0000]).unwrap();
        assert!(r.mil);
        assert_eq!(r.dtc_count, 2);
        let m = |n: &str| r.monitors.iter().find(|m| m.name == n).unwrap().clone();
        assert!(m("misfire").supported && m("misfire").complete);
        assert!(!m("fuel system").supported);
        assert!(m("comprehensive components").supported && !m("comprehensive components").complete);
        assert!(m("catalyst").supported && m("catalyst").complete);
        assert!(m("oxygen sensor").supported && !m("oxygen sensor").complete);
        assert!(decode(&[0x41, 0x00]).is_none());
    }
}
