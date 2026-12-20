//! Settings chosen when the firmware is built, from variables of the build's
//! environment, which `cargo xtask` sets from its options:
//!
//! | Variable | Default | |
//! |---|---|---|
//! | `NEWMODEM_CENTRE_HZ` | 2489000000 | centre of the cell's channel |
//! | `NEWMODEM_SSB_OFFSET` | -10 | its synchronisation block, in subcarriers from the centre |
//! | `NEWMODEM_PING` | 10.45.0.1 | whom it pings once online |
//!
//! A value that cannot be used stops the build.

/// Centre of the channel.
pub const CENTRE_HZ: u32 = {
    let hz = number(option_env!("NEWMODEM_CENTRE_HZ"), 2_489_000_000);
    // The ESP32-S3's radio covers the 2.4 GHz band, in steps of a kilohertz.
    assert!(hz >= 2_400_000_000 && hz <= 2_500_000_000, "NEWMODEM_CENTRE_HZ: 2400 to 2500 MHz");
    assert!(hz % 1_000 == 0, "NEWMODEM_CENTRE_HZ: whole kilohertz");
    hz as u32
};
/// The same, in megahertz and the kilohertz above that, as the radio takes it.
pub const CENTRE_MHZ: u32 = CENTRE_HZ / 1_000_000;
pub const CENTRE_KHZ: i32 = (CENTRE_HZ % 1_000_000 / 1_000) as i32;

/// Where the cell's synchronisation block lies.
pub const SSB_OFFSET: i16 = {
    let offset = number(option_env!("NEWMODEM_SSB_OFFSET"), -10);
    // The block of 240 subcarriers has to fit the channel of 300.
    assert!(offset >= -30 && offset <= 30, "NEWMODEM_SSB_OFFSET: -30 to 30 subcarriers");
    offset as i16
};

/// Whom the phone pings: by default the network's own end of the session,
/// as Open5GS sets it up.
pub const PING: [u8; 4] = match option_env!("NEWMODEM_PING") {
    Some(text) => address(text),
    None => [10, 45, 0, 1],
};

/// A whole number, perhaps negative, or `default` if there is none.
const fn number(text: Option<&str>, default: i64) -> i64 {
    let Some(text) = text else { return default };
    let bytes = text.as_bytes();
    let negative = !bytes.is_empty() && bytes[0] == b'-';
    let mut i = negative as usize;
    assert!(i < bytes.len(), "not a number");
    let mut value = 0i64;
    while i < bytes.len() {
        assert!(bytes[i].is_ascii_digit(), "not a number");
        value = value * 10 + (bytes[i] - b'0') as i64;
        i += 1;
    }
    if negative {
        -value
    } else {
        value
    }
}

/// An IPv4 address in dotted form.
const fn address(text: &str) -> [u8; 4] {
    let bytes = text.as_bytes();
    let (mut out, mut part, mut i, mut digits) = ([0u8; 4], 0, 0, 0);
    let mut value = 0u32;
    while i <= bytes.len() {
        if i == bytes.len() || bytes[i] == b'.' {
            assert!(part < 4 && digits > 0 && value <= 255, "NEWMODEM_PING: an IPv4 address");
            out[part] = value as u8;
            (part, value, digits) = (part + 1, 0, 0);
        } else {
            assert!(bytes[i].is_ascii_digit(), "NEWMODEM_PING: an IPv4 address");
            value = value * 10 + (bytes[i] - b'0') as u32;
            digits += 1;
        }
        i += 1;
    }
    assert!(part == 4, "NEWMODEM_PING: an IPv4 address");
    out
}
