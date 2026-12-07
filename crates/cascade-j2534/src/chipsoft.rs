//! A CHIPSOFT J2534 adapter without its vendor DLL, as a [`PassThru`]: the
//! `chipsoft-j2534` crate speaks the adapter's USB protocol over its serial
//! port, so this works on any OS (feature `chipsoft`).

use std::time::{Duration, Instant};

use crate::{Error, PassThru};
use chipsoft_j2534 as cs;

pub struct ChipsoftPassThru<P: cs::Port> {
    pub dev: cs::Device<P>,
    channel: Option<cs::ChannelId>,
    t0: Instant,
}

impl ChipsoftPassThru<cs::SerialLink> {
    /// Open the adapter at `path`, or the first one attached with `"auto"`.
    pub fn open(path: &str) -> Result<Self, Error> {
        Ok(Self::new(cs::Device::open_path(path).map_err(err)?))
    }
}

impl<P: cs::Port> ChipsoftPassThru<P> {
    pub fn new(dev: cs::Device<P>) -> Self {
        Self {
            dev,
            channel: None,
            t0: Instant::now(),
        }
    }

    fn channel(&self) -> Result<cs::ChannelId, Error> {
        self.channel
            .ok_or_else(|| Error::new(cs::j2534::ERR_INVALID_CHANNEL_ID, "no channel connected"))
    }
}

fn err(e: cs::Error) -> Error {
    Error::new(e.code, e.message)
}

/// RxStatus bits of messages that are not ECU data.
const NOT_DATA: u32 =
    cs::rx_status::TX_MSG_TYPE | cs::rx_status::START_OF_MESSAGE | cs::rx_status::TX_INDICATION;

impl<P: cs::Port> PassThru for ChipsoftPassThru<P> {
    fn connect_iso14230(&mut self, baud: u32, config: &[(u32, u32)]) -> Result<(), Error> {
        let ch = self
            .dev
            .connect(cs::protocol::ISO14230, 0, baud)
            .map_err(err)?;
        self.channel = Some(ch);
        self.dev.set_config(ch, config).map_err(err)?;
        self.dev.pass_all(ch).map_err(err)?;
        Ok(())
    }

    fn fast_init(&mut self, request: &[u8]) -> Result<Vec<u8>, Error> {
        let ch = self.channel()?;
        match self.dev.fast_init(ch, request) {
            Ok(m) => Ok(m.data),
            Err(e) if e.is_no_response() => Ok(Vec::new()),
            Err(e) => Err(err(e)),
        }
    }

    fn write(&mut self, msg: &[u8], timeout: Duration) -> Result<(), Error> {
        let ch = self.channel()?;
        self.dev
            .write(ch, &cs::Message::new(ch, msg), timeout)
            .map_err(err)
    }

    fn read(&mut self, timeout: Duration) -> Result<Option<Vec<u8>>, Error> {
        let ch = self.channel()?;
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            let msgs = self.dev.read(ch, 1, left).map_err(err)?;
            match msgs.into_iter().next() {
                Some(m) if m.rx_status & NOT_DATA == 0 && !m.data.is_empty() => {
                    return Ok(Some(m.data));
                }
                Some(_) => continue,
                None => return Ok(None),
            }
        }
    }

    fn clear_rx(&mut self) -> Result<(), Error> {
        let ch = self.channel()?;
        self.dev.clear_rx(ch).map_err(err)
    }

    fn battery_mv(&mut self) -> Result<u32, Error> {
        self.dev.battery_mv().map_err(err)
    }

    fn elapsed(&self) -> Duration {
        self.t0.elapsed()
    }

    fn idle(&mut self, d: Duration) {
        std::thread::sleep(d)
    }
}
